"""Compares and searches settings of the controller, see README.md.

usage: python optimize.py                      search
       python optimize.py kp,kd,vkp,vki,cutoff ...   compare these settings

Each setting is simulated with all models that fit to the recordings, the worst
one counts. The gravity can not be calculated from recordings while balancing.
"""
import itertools
import sys

import numpy as np

PERIOD = 0.01
SUBSTEPS = 5
STEP = PERIOD / SUBSTEPS
ANGLE_DELAY = 0.010  # angle arrives later than the gyro, measured
MODELS = np.array(list(itertools.product(
    (25, 45, 75),             # gravity in 1/s^2
    (0.31, 0.38, 0.46),       # drive
    (0.006, 0.010, 0.016))))  # delay of the gyro in s
VIBRATION = 24  # Hz, measured frequency of the gyro signal while standing
MARGIN = 8  # required additional delay in ms
CURRENT = (100, 15, 12, 3, 45)


def butterworth(cutoff):
    """second order low pass"""
    k = np.tan(np.pi * cutoff * PERIOD)
    norm = 1 / (1 + np.sqrt(2) * k + k * k)
    return k * k * norm, 2 * (k * k - 1) * norm, (1 - np.sqrt(2) * k + k * k) * norm


def simulate(settings, seconds, push=0.0, noise=0.0, vibration=0.0, extra_delay=0.0):
    """linear model, returns angle in degree and velocity in rev/s: [time, setting, model]

    push: rate in degree/s at the start, noise: random pushes, vibration: signal added to the gyro
    """
    kp, kd, vkp, vki, cutoff = (x[:, None] for x in np.array(settings, float).T)
    gravity, drive, delay = (x[None, :] for x in MODELS.T)
    delay = delay + extra_delay
    b0, a1, a2 = butterworth(cutoff)
    shape = (len(settings), len(MODELS))
    length = 64
    angles, rates = np.zeros((length,) + shape), np.zeros((length,) + shape)
    angle, rate = np.zeros(shape), np.full(shape, push * np.pi / 180)
    velocity, integral = np.zeros(shape), np.zeros(shape)
    x1 = x2 = y1 = y2 = np.zeros(shape)
    rows, columns = np.indices(shape)
    late_gyro = np.broadcast_to(np.rint(delay / STEP).astype(int), shape)
    late_angle = np.broadcast_to(np.rint((delay + ANGLE_DELAY) / STEP).astype(int), shape)
    random = np.random.default_rng(1)
    result_angle, result_velocity, result_acceleration = [], [], []
    now = 0
    for sample in range(int(seconds / PERIOD)):
        measured = angles[(now - late_angle) % length, rows, columns]
        x0 = rates[(now - late_gyro) % length, rows, columns]
        x0 = x0 + vibration * np.pi / 180 * np.sin(2 * np.pi * VIBRATION * sample * PERIOD)
        y0 = b0 * (x0 + 2 * x1 + x2) - a1 * y1 - a2 * y2
        x1, x2, y1, y2 = x0, x1, y0, y1
        integral = integral + velocity * PERIOD
        acceleration = -kp * measured - kd * y0 + vkp * velocity + vki * integral
        velocity = np.clip(velocity + acceleration * PERIOD, -100, 100)
        # the motors change their speed immediately
        rate = rate + drive * 2 * np.pi * acceleration * PERIOD
        rate = rate + noise * np.pi / 180 * random.standard_normal()
        for _ in range(SUBSTEPS):
            rate = np.clip(rate + gravity * angle * STEP, -100, 100)
            angle = np.clip(angle + rate * STEP, -100, 100)
            now += 1
            angles[now % length], rates[now % length] = angle, rate
        result_angle.append(angle * 180 / np.pi)
        result_velocity.append(velocity)
        result_acceleration.append(acceleration)
    return np.array(result_angle), np.array(result_velocity), np.array(result_acceleration)


def rate_settings(settings):
    """columns: largest and typical value of each criterion"""
    angle, velocity, _ = simulate(settings, 4, push=30)
    # still moving after 2s
    rest = np.abs(angle[200:]).max(0)
    way = np.abs(np.cumsum(velocity, 0) * PERIOD).max(0) * 22
    peak = np.abs(angle).max(0)
    noisy_angle, noisy_velocity, _ = simulate(settings, 12, noise=1)
    sway = noisy_angle[200:].std(0)
    speed = noisy_velocity[200:].std(0)
    acceleration = simulate(settings, 2, vibration=1)[2][100:].std(0)
    # largest additional delay in ms with that it still calms down
    margin = np.zeros(sway.shape)
    for extra in (4, 8, 12, 16, 20):
        delayed = np.abs(simulate(settings, 4, push=30, extra_delay=extra / 1000)[0])
        # smaller during the last second than during the first one
        stable = delayed[300:].max(0) < 0.5 * delayed[:100].max(0)
        margin = np.where(stable & (margin == extra - 4), extra, margin)
    return {"margin": margin, "peak": peak, "rest": rest, "way": way, "sway": sway, "speed": speed, "tremble": acceleration}


def show(settings, result, order):
    print("   kp   kd  vkp  vki cutoff | push: angle  way cm  rest | sway: angle  speed | tremble | margin ms")
    for i in order:
        r = {name: value[i].max() for name, value in result.items()}
        print("%5.0f %4.0f %4.0f %4.0f %6.0f | %11.2f %7.1f %5.2f | %11.3f %6.4f | %7.3f | %5.0f"
              % (*settings[i], r["peak"], r["way"], r["rest"], r["sway"], r["speed"], r["tremble"],
                 result["margin"][i].min()))


def main(arguments):
    if arguments:
        settings = [CURRENT] + [tuple(float(x) for x in argument.split(",")) for argument in arguments]
        show(settings, rate_settings(settings), range(len(settings)))
        return
    # vki below 3 looks good here, but the angle zero of the robot is wrong by about 1 degree.
    # It rolls about kp * offset / vki revolutions until the integral compensates that.
    settings = [CURRENT] + list(itertools.product(
        (80, 100, 120, 140), (8, 10, 12, 15, 18), (6, 8, 10, 12, 15), (3, 6, 10), (20, 25, 30, 45)))
    result = rate_settings(settings)
    worst = {name: value.max(1) for name, value in result.items()}
    # relative to the current values, has to calm down with every model
    score = sum(worst[name] / worst[name][0] for name in ("sway", "speed", "way", "tremble"))
    score[(worst["rest"] > 0.3) | (result["margin"].min(1) < MARGIN)] = np.inf
    print("current:")
    show(settings, result, [0])
    print("\nlowest sum of sway, speed, way and tremble:")
    show(settings, result, np.argsort(score)[:8])
    for limit in (0.8, 0.6, 0.4):
        allowed = np.where(worst["tremble"] <= limit * worst["tremble"][0], score, np.inf)
        order = [i for i in np.argsort(allowed)[:4] if np.isfinite(allowed[i])]
        print(f"\nbest with at most {limit * 100:.0f}% of the tremble:")
        show(settings, result, order)


if __name__ == "__main__":
    main(sys.argv[1:])
