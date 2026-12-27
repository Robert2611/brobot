"""Fits the model to the reaction to the known pulses, see README.md.

usage: python fit_pulses.py recording.csv [...]

evaluate.py compares the measured signals directly. While balancing this is distorted
by vibrations, because the controller reacts to them. The pulses do not
depend on the vibrations, so the whole control loop is simulated and compared here.
"""
import sys

import numpy as np

from evaluate import PERIOD, QUIET_SAMPLES, Recording

SAMPLES = 150  # length of the reaction
SUBSTEPS = 5
ANGLE_DELAY = 0.010  # angle arrives later than the gyro, measured
SCALE = (0.07, 0.005, 0.22)  # typical size of velocity, angle and rate


def reaction(settings, gravity, drive, delay):
    """velocity, angle and rate after an acceleration of 1 rev/s^2 for one sample"""
    step = PERIOD / SUBSTEPS
    size = SAMPLES * SUBSTEPS
    angles, rates = np.zeros(size + 1), np.zeros(size + 1)
    times = np.arange(size + 1) * step
    result = np.zeros((SAMPLES, 3))
    velocity = integral = 0.0
    for sample in range(SAMPLES):
        now = sample * PERIOD
        angle = np.interp(now - delay - ANGLE_DELAY, times, angles)
        rate = np.interp(now - delay, times, rates)
        integral += velocity * PERIOD
        acceleration = (-settings["a_kp"] * angle - settings["a_kd"] * rate + settings["v_kp"] * velocity
                        + settings["v_ki"] * integral + (sample == 0))
        velocity += acceleration * PERIOD
        result[sample] = velocity, angle, rate
        first = sample * SUBSTEPS
        speed = rates[first] + drive * 2 * np.pi * acceleration * PERIOD
        for i in range(first, first + SUBSTEPS):
            speed += gravity * angles[i] * step
            rates[i + 1] = speed
            angles[i + 1] = angles[i] + speed * step
    return result


def load(path):
    recording = Recording(path)
    settings = dict(entry.split("=") for entry in recording.settings.split())
    settings = {name: float(value) for name, value in settings.items()}
    # lost samples: back to a constant period
    times = np.concatenate([[0], np.cumsum(recording.period[1:] / 1000)])
    regular = np.arange(0, times[-1], PERIOD)
    signals = [np.interp(regular, times, x) for x in (recording.velocity, recording.angle, recording.rate)]
    return settings, signals, np.round(np.interp(regular, times, recording.excitation))


def error(data, parameters):
    total = 0
    for settings, signals, excitation in data:
        response = reaction(settings, *parameters)
        for i, signal in enumerate(signals):
            model = np.convolve(excitation, response[:, i])[:len(signal)]
            total += np.var(((signal - model) / SCALE[i])[QUIET_SAMPLES - 20:])
    return total / len(data) / 3


def main(paths):
    data = [load(path) for path in paths]
    results = []
    for gravity in (0, 15, 30, 45, 60, 75, 90):
        for drive in np.arange(0.24, 0.561, 0.04):
            for delay in np.arange(0, 0.0241, 0.004):
                result = error(data, (gravity, drive, delay))
                if np.isfinite(result):
                    results.append((result, gravity, drive, delay * 1000))
    print("error gravity drive delay ms, the best result for each gravity:")
    for gravity in sorted({result[1] for result in results}):
        print("%.3f  %5.0f  %.2f  %4.0f" % min(result for result in results if result[1] == gravity))


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    np.seterr(all="ignore")
    main(sys.argv[1:])
