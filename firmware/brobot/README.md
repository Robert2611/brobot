# BroBot firmware

## Tests

The tests run on the PC, no hardware is needed (a C++ compiler like gcc has to be installed):

    pio test -e native

`test/mocks` contains replacements for the Arduino core and the libraries.
`Pendulum.h` simulates the robot, controlled by the original code. `main.cpp`
and `WebInterface.cpp` are not covered by the tests. The web page has its own test
in `test_web/test_page.js`.

## Further documentation

- [docs/knowledge.md](docs/knowledge.md): what we learned about the sensor, the
  controller and the hardware
- [simulation/README.md](simulation/README.md): simulation on the PC, recording and
  evaluation of measurements

## Flashing without PlatformIO

GitHub Actions builds `brobot.bin` and `remote.bin` for every push, they are
attached to the run of the workflow "Firmware" (login needed). To flash them open
https://espressif.github.io/esptool-js/ in Chrome or Edge and write the
file to address **0x0**. Lift the wheels, the robot starts immediately.

## Start

Do not move the robot during the first seconds, the gyro is calibrated.
If the LED blinks fast, the sensor was not found.

The motors start as soon as the robot is upright and the accelerometer confirms
the angle for 0.3s. The web page shows the angle and the deviation of both.

The tab "Test" shows the values of the sensor, how often and why the motors were
switched off and turns the motors at a constant speed without the controller.

## Control by phone

1. Connect the phone to the WiFi of the robot, name and password are defined in
   `src/Configuration.h`. Please change the password. The phone may warn that
   there is no internet, stay connected.
2. Open http://192.168.4.1 in the browser (type `http://` as well).

The buttons below the joystick start programs, the button of the running program
stops it. The tab "Programme" has a square, a line and a turn with adjustable size. Keep the page open, the
program stops if the phone locks. Any joystick movement cancels it. In the tab "Malen" the robot follows a line drawn with the
finger, up is the direction it looks to. If the
distances are wrong, adjust `WHEEL_DIAMETER_CM` in `src/Configuration.h`.

Turns are calculated from the steps of the wheels. If the robot turns too little,
increase the distance of the wheels on the page and copy it to
`WHEEL_DISTANCE_CM` in `src/Configuration.h`. With `TURN_WITH_GYRO` the
sensor is used instead; if the page then reports a wrong turning direction, change
`YAW_DIRECTION`.

The remote can be used at the same time and has priority. Without any command
or if the connection is lost, the robot balances on the spot. The page is
located in `web/index.html`, changed settings are lost at power off.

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
