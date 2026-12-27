"""Evaluates recordings of the robot (tab "Test" of the web page), see README.md.

usage: python evaluate.py recording.csv [second_recording.csv ...]

The parameters of the model are calculated for each file and checked with all files.
"""
import sys

import numpy as np

QUIET_SAMPLES = 400  # same as in Recorder.cpp
PERIOD = 0.01


class Recording:
    def __init__(self, path):
        with open(path) as file:
            self.settings = file.readline().strip("# \n")
        data = np.genfromtxt(path, delimiter=",", skip_header=2)
        self.period, self.angle, self.rate, self.setpoint, self.velocity, self.excitation = data.T
        self.path = path

    def terms(self, delay, window):
        """Change of the rate within the window and what the model explains it with.

        d(rate)/dt = gravity * (angle - offset) + drive * d(wheel speed)/dt
        velocity[i] is reached between sample i and i + 1, delay in seconds is
        the additional time until the sensor shows the effect.
        """
        time = np.arange(len(self.rate)) * PERIOD
        # speed of the wheels in rad/s, seen by sample i
        wheel = np.interp(time - PERIOD - delay, time, self.velocity) * 2 * np.pi
        integral = np.concatenate([[0], np.cumsum((np.sin(self.angle[1:]) + np.sin(self.angle[:-1])) / 2 * PERIOD)])
        begin, end = 10, len(self.rate) - window
        difference = lambda x: x[begin + window:end + window] - x[begin:end]
        matrix = np.column_stack([difference(integral), difference(wheel), np.full(end - begin, window * PERIOD)])
        return matrix, difference(self.rate)


def quality(matrix, change, parameters):
    """part of the change that is explained by the model, 1 = everything"""
    return 1 - np.var(change - matrix @ parameters) / np.var(change)


def fit(recording, window=8):
    best = None
    for delay in np.arange(0, 0.0601, 0.001):
        matrix, change = recording.terms(delay, window)
        parameters = np.linalg.lstsq(matrix, change, rcond=None)[0]
        result = quality(matrix, change, parameters)
        if best is None or result > best[0]:
            best = (result, delay, parameters)
    return best


def describe(recording):
    print(f"\n{recording.path}: {len(recording.rate)} samples\n  {recording.settings}")
    period = recording.period[1:]
    print(f"  period: mean {period.mean():.2f}ms, longest {period.max():.1f}ms, {np.sum(period > 15)} lost samples")
    quiet = slice(0, QUIET_SAMPLES)
    degree = 180 / np.pi
    print(f"  standing: angle {recording.angle[quiet].mean() * degree:+.2f} +-{recording.angle[quiet].std() * degree:.2f} deg,"
          f" rate +-{recording.rate[quiet].std() * degree:.1f} deg/s, velocity +-{recording.velocity[quiet].std():.3f} rev/s")
    if len(recording.rate) >= QUIET_SAMPLES:
        # vibration: part of the gyro signal above 10 Hz
        window = np.hanning(QUIET_SAMPLES)
        signal = (recording.rate[quiet] - recording.rate[quiet].mean()) * window * degree
        spectrum = np.abs(np.fft.rfft(signal)) ** 2
        frequency = np.fft.rfftfreq(QUIET_SAMPLES, PERIOD)
        fast = frequency > 10
        size = np.sqrt(2 * spectrum[fast].sum() / QUIET_SAMPLES / (window ** 2).sum())
        print(f"  vibration: +-{size:.1f} deg/s, strongest at {frequency[fast][spectrum[fast].argmax()]:.0f} Hz")
    rest = slice(QUIET_SAMPLES, None)
    if len(recording.rate) > QUIET_SAMPLES:
        print(f"  pulses: angle up to {np.abs(recording.angle[rest]).max() * degree:.1f} deg,"
              f" velocity up to {np.abs(recording.velocity[rest]).max():.2f} rev/s")


def main(paths):
    recordings = [Recording(path) for path in paths]
    for recording in recordings:
        describe(recording)
    for recording in recordings:
        result, delay, (gravity, drive, constant) = fit(recording)
        print(f"\nmodel of {recording.path}: explains {result * 100:.0f}% of the movement")
        # can be passed to simulate.cpp
        print(f"  gravity={gravity:.1f} drive={drive:.3f} delay={delay * 1000:.0f}")
        print(f"  angle without falling: {-constant / gravity * 180 / np.pi:+.2f} deg")
        for other in recordings:
            if other is not recording:
                matrix, change = other.terms(delay, 8)
                print(f"  explains {quality(matrix, change, [gravity, drive, constant]) * 100:.0f}% of {other.path}")


if __name__ == "__main__":
    if len(sys.argv) < 2:
        sys.exit(__doc__)
    main(sys.argv[1:])
