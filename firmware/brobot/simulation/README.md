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

## Finding better values for the controller

Not done yet, the masses of the model are still estimated. Plan:

1. Replace the estimated model by the measured one.
2. Vary `kp`, `kd`, `vkp` and `vki` in the simulation. Prefer values that also
   work with a larger delay and other masses, not just the ones with the least
   movement.
3. Record the best two or three with the robot and compare the line "standing" and
   the reaction to the pulses.
4. Copy the result to the default values in `src/Brobot.h`.
