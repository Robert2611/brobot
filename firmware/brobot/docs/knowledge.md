# What we know about the robot

Results of measurements, simulations and errors, so that they do not have to be
found again. Simulated results use estimated masses if nothing else is said.

## Hardware

- Wheels: diameter 7cm, distance 11cm (measured). Most of the weight is the battery
  (9.6V NiMH), about 9cm above the axis. The motors are symmetric to the axis.
- Motors with 200 steps, DRV8825 with 1/4 microsteps. The speed of the wheels was checked
  and is correct.
- A loose cable of one motor makes it stutter and hardly turn. The tab
  "Test" turns the motors without the controller to tell this from other problems.
- Pin 16 (step of motor 1) and 17 (microsteps) are used by the Arduino core at the start
  to search for PSRAM. So the pins are configured in `Brobot::begin()` and not in the
  constructor. It was never proven that this caused a problem.

## Sensor

- `DMP::getAngle()` is the pitch of the DMP, its change is `-gyro.y` for an upright robot.
  Upside down it shows about 180 degree.
- Measured with the robot: 101 samples per second, gyro / angle 0.97 and the angle
  arrives 10ms (one sample) later than the gyro.
- **The scale of the gyro values in the DMP packet is not documented.** We assumed 16.4 per
  degree/s, which was wrong: the damping was far too weak, the robot swayed and needed
  Kd=88. The rate is now read from the registers, where 16.4 is specified for +-2000
  degree/s. In the simulation Kd=88 with a rate of 1/6 behaves like Kd=15 with the right one.
- Comparing gyro and angle sample by sample is misleading: lost samples or a delay also
  give a value below 1 (0.41 was shown for a working sensor).
  `Brobot::updateRateRatio` therefore measures the period and searches for the delay.
- After switching on upside down the motors once moved wildly. Probably the DMP reports
  an upright robot until it has found the orientation, this was not proven. The motors
  now only start if the accelerometer confirms the angle for 0.3s.

## Controller

    a = angle PD - velocity PI,   velocity += a * 10ms

- The result is an acceleration. With only the P part of the angle the wheels keep
  turning at angle 0, they only slow down when the robot is tilted to the other side.
- The controller of the velocity has to push in the "wrong" direction: to drive forward the
  wheels first go back, so that the robot leans forward.
- The integral of the velocity acts like a spring to the starting point and also
  compensates a wrong angle zero. The maximum integral 5 corresponds to 5/100 rad = 2.9
  degree. With Ki=60 and maximum 3 the limit is already reached after 1cm.
- Only the angle controller (all velocity values 0) balances for a while but slowly gets
  faster until the wheels reach their limit.
- Defaults: angle 100/0/15, velocity 12/3/0, maximum integral 5, cutoff of the rate 45Hz.

Simulated limits with the default values (`program robustness`):

| Change | Result |
|---|---|
| delay up to 25ms | stands still |
| delay 30ms and more | drives back and forth with full speed |
| rate of the gyro x0.5 | sways heavily |
| rate x0.25 or less, or wrong sign | falls |
| wheels only half as fast as calculated | sways heavily |
| angle zero wrong by 6 degree | rolls away |

First steps for tuning by hand:

| Behaviour | Change |
|---|---|
| fast trembling | lower Kd of the angle |
| slow swaying | raise Kd of the angle a bit |
| rolls away slowly | raise Ki of the velocity or calibrate the angle |

## Measurement 2026-12-27

Two recordings with the default values (`simulation/recordings`):

- Standing: angle +-0.3 degree, velocity +-0.06 to 0.08 rev/s, slow sway with about 2 Hz.
- The gyro shows a strong vibration of about 24 Hz (+-12 degree/s), the angle does not. The
  controller passes it to the motors. **The source is unknown**: it does not fit to the
  model of a rigid robot, so it may be a resonance (rotor of the motors, tyres, frame).
  Whether Kd keeps it alive can be checked with a recording with a lower Kd and cutoff.
- The angle zero was wrong by 0.8 and 1.5 degree, 30s apart. So it changes and can not be
  fixed by `ACCEL_OFFSETS` alone. This is why Ki of the velocity should not be below 3:
  with 1 the robot rolls about 0.5m before 1.5 degree are compensated.
- Fitted to the pulses: drive 0.31 to 0.46 (estimated from the masses: 0.36), delay about
  12ms. The gravity can not be determined, the two recordings contradict each other.
- About 1% of the samples get lost (period 20 to 34ms instead of 10ms).

Result of `optimize.py`: the default values are already close to the optimum for the slow
movement. Only the vibration can be reduced clearly. A low cutoff alone is no
solution, since it costs margin: with 100/15/12/3 the simulated limit of the delay drops from
26ms (45Hz) to 18ms (20Hz). Together with a lower Kd it stays the same. Candidates, not tested
with the robot yet:

| Angle Kp/Kd | Velocity Kp/Ki | Cutoff | Expected |
|---|---|---|---|
| 100/12 | 8/3 | 25 | half of the vibration at the motors, a bit softer |
| 120/15 | 12/3 | 45 | about 10% less sway, same vibration |

## Programs

- A program must never wait until the robot stands still. It always sways a bit; with
  a tolerance of 0.7cm the square stopped at the first corner. Now a step is finished
  close to its target and the next one corrects the rest (all targets are relative
  to the start).
- Turns are calculated from the steps. This has no delay, but slipping wheels are not
  noticed. The robot turned a bit too little with the measured 11cm, 11.5cm is a
  first guess.
- Drawn paths (`PathFollower`): the robot always heads to a point 4cm in front of it on the
  path, which also corrects errors of the position. It slows down before tight curves and
  turns on the spot if the direction differs by more than 60 degree. Simulated error about
  1cm for round shapes, sharp corners are cut by up to 5cm. Slipping wheels are not noticed.
- The page sends a path in small parts and waits for the answer after each one, because the
  web server gets longer messages in pieces that would have to be assembled.
- The speed difference of the wheels is ramped (`TURN_ACCELERATION`), a jump could make
  the motors lose steps.
- A thumb on the joystick is never exactly horizontal, so the page suppresses the
  smaller direction close to an axis.

## Software

- Newer versions of the platform `espressif32` have an incompatible ESP-NOW interface,
  all versions are pinned in `platformio.ini`.
- The motor task never waits and uses core 1 alone. Sensor, WiFi and web server run on
  core 0, the sensor with the higher priority.
- The remote sends on WiFi channel 1, so the access point has to use it as well.
- Changed settings are lost at power off on purpose: try them on the page and copy good
  ones to the source code.

## Open points

- Test the candidates for the controller from above with recordings.
- Source of the vibration of 24 Hz.
- Exact value for `WHEEL_DISTANCE_CM`.
