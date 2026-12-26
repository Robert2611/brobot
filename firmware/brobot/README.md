# BroBot firmware

## Tests

The tests run on the PC, no hardware is needed (a C++ compiler like gcc has to be installed):

    pio test -e native

`test/mocks` contains replacements for the Arduino core and the libraries.
`Pendulum.h` simulates the robot, controlled by the original code. `main.cpp`
is not covered by the tests.

## Start

Do not move the robot during the first seconds, the gyro is calibrated.
If the LED blinks fast, the sensor was not found.

## Calibration of the angle

Needed if the robot always rolls in one direction:

1. Enable `CALIBRATE_ACCEL` in `src/Configuration.h` and upload.
2. Start the robot while it is held upright, exactly in balance and still. The motors stay off.
3. Copy the first three values from the serial monitor to `ACCEL_OFFSETS`.
4. Disable `CALIBRATE_ACCEL` and upload again.

## Check after changes at the sensor

Enable `DEBUG` in `src/Configuration.h` and lift the wheels. The output is
angle, angle rate, velocity and acceleration. The rate must be positive
while the angle increases.
