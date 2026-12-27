// Simulation of the robot, controlled by the original firmware code.
#ifndef PENDULUM_H
#define PENDULUM_H

#include "Brobot.h"
#include "Configuration.h"
#include <deque>

// the motors start after the angle was confirmed for some time
inline void waitForStart(Brobot &brobot, float angle = 0)
{
    for (int i = 0; i < 40 && !brobot.isBalancing(); i++)
        brobot.updateSpeed(angle, 0);
}

struct Pendulum
{
    // measured: wheel diameter 7cm, center of mass 9cm above the axis
    static constexpr double RADIUS = 0.035;
    static constexpr double LENGTH = 0.09;
    // estimated masses in kg: battery with frame, two motors, two wheels
    static constexpr double BODY = 0.31;
    static constexpr double MOTORS = 0.56;
    static constexpr double WHEELS = 0.13;

    // The model: d(rate)/dt = gravityGain * sin(tilt) - driveGain * (acceleration of the wheels in rad/s^2)
    // Calculated from the estimated masses, replace them by the values of simulation/evaluate.py.
    static constexpr double ML = BODY * LENGTH;
    static constexpr double INERTIA = 1.1 * BODY * LENGTH * LENGTH + MOTORS * 0.042 * 0.042 / 6;
    static constexpr double DRIVE = (BODY + MOTORS + WHEELS) * RADIUS * RADIUS;
    static constexpr double TOTAL = INERTIA + 2 * ML * RADIUS + DRIVE;
    double gravityGain = ML * 9.81 / TOTAL;
    double driveGain = (ML * RADIUS + DRIVE) / TOTAL;

    // errors for the simulation: scale of the gyro, real speed of the wheels relative
    // to the calculated one, wrong angle zero in rad, noise of the gyro in rad/s
    double gyroScale = 1;
    double wheelScale = 1;
    double angleOffset = 0;
    double gyroNoise = 0;

    double tilt = 0;
    double rate = 0;
    double wheel = 0;
    bool fallen = false;
    // dead time of the measurement
    int delayMillis = 8;

    // slowly changing error of the angle in rad, lets the robot sway like the real one
    double sway = 0;

    // position on the floor in cm and heading in rad (positive: right),
    // only available with simulateMotors, calculated from the step pulses
    bool simulateMotors = false;
    double trackWidth = 15;
    double x = 0, y = 0, heading = 0;

    // one control period of 10ms
    void step(Brobot &brobot)
    {
        // somebody holds the robot until the motors start
        for (int i = 0; i < 40 && !started && !brobot.isBalancing(); i++)
            control(brobot, tilt, 0);
        started = true;
        if (!simulateMotors)
            fakeArduino().nowMicros += 10000;
        double before = brobot.getVelocity();
        time += 0.01;
        control(brobot, delayed(tilts, tilt) + angleOffset + sway * sin(2 * PI * 0.5 * time),
                gyroScale * delayed(rates, rate) + gyroNoise * (rand() % 2001 - 1000) / 1000);
        double acceleration = wheelScale * (brobot.getVelocity() - before) / 0.01 * 2 * PI;
        for (int i = 0; i < 10; i++)
        {
            if (simulateMotors)
                drive(brobot);
            integrate(acceleration, wheelScale * brobot.getVelocity());
        }
    }

    void run(Brobot &brobot, double seconds)
    {
        for (int i = 0; i < seconds * 100 && !fallen; i++)
            step(brobot);
    }

private:
    std::deque<double> tilts, rates;
    bool started = false;
    double time = 0;

    // the sensor is mounted such that its angle is the negative tilt
    static void control(Brobot &brobot, double tilt, double rate)
    {
        brobot.updateSpeed(-tilt, -rate);
    }

    // 1ms with the real step pulses, turning right means that motor 2 is faster
    void drive(Brobot &brobot)
    {
        int steps[2] = {};
        fakeArduino().onWrite = [&](int pin, int level) {
            if (level == HIGH && pin == PIN_M1_STEP)
                steps[0] += fakeArduino().pins[PIN_M1_DIR] ? 1 : -1;
            if (level == HIGH && pin == PIN_M2_STEP)
                steps[1] += fakeArduino().pins[PIN_M2_DIR] ? 1 : -1;
        };
        uint32_t start = fakeArduino().nowMicros;
        for (int i = 0; i < 50; i++)
        {
            brobot.updateMotors();
            fakeArduino().nowMicros = start + (i + 1) * 20;
        }
        fakeArduino().onWrite = nullptr;
        const double centimeterPerStep = 2 * PI * RADIUS * 100 / 800;
        // the motors rotate the wheels relative to the tilted body
        double body = rate * 0.001 * RADIUS * 100;
        double forward = (steps[0] + steps[1]) / 2.0 * centimeterPerStep + body;
        heading += (steps[1] - steps[0]) * centimeterPerStep / trackWidth;
        x += cos(heading) * forward;
        y += sin(heading) * forward;
    }

    double delayed(const std::deque<double> &history, double current) const
    {
        return (int)history.size() > delayMillis ? history[history.size() - 1 - delayMillis] : current;
    }

    void integrate(double acceleration, double velocity)
    {
        rate += (gravityGain * sin(tilt) - driveGain * acceleration) * 0.001;
        tilt += rate * 0.001;
        wheel += velocity * 0.001;
        fallen = fabs(tilt) > PI / 3;
        tilts.push_back(tilt);
        rates.push_back(rate);
    }
};
#endif
