# Measurement and simulation

The simulation runs the original code of the controller (`src`) with a model of the
robot (`test/mocks/Pendulum.h`), so changes can be checked without the hardware.

## Simulation

    pio run -e simulation
    .pio/build/simulation/program robustness

On Windows the program is `.pio\build\simulation\program.exe`. A C++ compiler like
gcc has to be installed. Commands:

| Command | Result |
|---|---|
| `stand` | standing for 20s: does it fall, how much does it move |
| `robustness` | the same with different delays, wrong scales, noise, ... |
| `programs` | duration and accuracy of line, turn and square |
| `paths` | duration and largest error for drawn paths (circle, eight, corners, ...) |
| `record` | prints a simulated recording, same format as the robot |

All values can be changed, for example `robustness kp=100 kd=20` or
`programs sway=1`. Without a command all options with their default are printed.

## Measurement

1. Let the robot stand freely on the floor and press "Messung aufzeichnen" in the
   tab "Test". It stands still for 4s and then gives itself 11 known pulses.
2. Download the file on the same page. Two recordings are better than one, the
   second one shows if the model is right.
3. Evaluate them (needs Python with numpy):

       python simulation/evaluate.py first.csv second.csv

The first line of the file contains the settings of the controller, the values
are those of `Recorder::add`. `velocity` is the result calculated from the
angle and rate of the same line.

`evaluate.py` calculates the parameters of the model

    d(rate)/dt = gravity * sin(angle) + drive * d(wheel speed)/dt

and the delay between the wheels and the sensor. Use them for the simulation:

    .pio/build/simulation/program robustness gravity=40 drive=0.35 delay=12

"explains 95%" is the part of the movement the model describes. A low value means
noise, lost steps, play of the wheels or slipping tyres.

If the gyro vibrates, as it does with the real robot, this direct comparison is distorted
because the controller reacts to the vibration ("explains" is below 50%, the gravity
is useless). Use the reaction to the pulses instead:

    python simulation/fit_pulses.py first.csv second.csv

The recordings of the robot are in `recordings`, the first line of each file contains
the settings.

## Finding better values for the controller

    python simulation/optimize.py
    python simulation/optimize.py 100,12,8,3,25 120,15,12,3,45

The first command searches, the second one compares settings (kp, kd, vkp, vki,
cutoff) with the default. All models that fit to the recordings are used and the worst one
counts. `tremble` is the reaction to the measured vibration, `margin` the
additional delay that is still possible. The numbers are only useful to compare settings.

Check the result with the original code (`program robustness kp=...`) and then with a
recording. Compare "standing" and "vibration" of `evaluate.py`. Copy the best values to
`src/Brobot.h`.
