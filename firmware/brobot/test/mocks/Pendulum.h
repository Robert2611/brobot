// Simulation of the robot, controlled by the original firmware code.
#ifndef PENDULUM_H
#define PENDULUM_H

#include "Brobot.h"
#include <deque>

struct Pendulum
{
    // measured: wheel diameter 7cm, center of mass 9cm above the axis
    static constexpr double RADIUS = 0.035;
    static constexpr double LENGTH = 0.09;
    // estimated: battery with frame, two motors, two wheels
    static constexpr double BODY = 0.31;
    static constexpr double MOTORS = 0.56;
    static constexpr double WHEELS = 0.13;

    double tilt = 0;
    double rate = 0;
    double wheel = 0;
    bool fallen = false;
    // dead time of the measurement
    int delayMillis = 8;

    // one control period of 10ms
    void step(Brobot &brobot)
    {
        fakeArduino().nowMicros += 10000;
        double before = brobot.getVelocity();
        control(brobot, delayed(tilts, tilt), delayed(rates, rate));
        double acceleration = (brobot.getVelocity() - before) / 0.01 * 2 * PI;
        for (int i = 0; i < 10; i++)
            integrate(acceleration, brobot.getVelocity());
    }

    void run(Brobot &brobot, double seconds)
    {
        for (int i = 0; i < seconds * 100 && !fallen; i++)
            step(brobot);
    }

private:
    std::deque<double> tilts, rates;

    // the sensor is mounted such that its angle is the negative tilt
    static void control(Brobot &brobot, double tilt, double rate)
    {
        brobot.updateSpeed(-tilt, -rate);
    }

    double delayed(const std::deque<double> &history, double current) const
    {
        return (int)history.size() > delayMillis ? history[history.size() - 1 - delayMillis] : current;
    }

    void integrate(double acceleration, double velocity)
    {
        const double ml = BODY * LENGTH;
        const double inertia = 1.1 * BODY * LENGTH * LENGTH + MOTORS * 0.042 * 0.042 / 6;
        const double drive = (BODY + MOTORS + WHEELS) * RADIUS * RADIUS;
        const double coupling = ml * RADIUS * cos(tilt);
        rate += (ml * 9.81 * sin(tilt) + ml * RADIUS * sin(tilt) * rate * rate
                 - (coupling + drive) * acceleration)
                / (inertia + 2 * coupling + drive) * 0.001;
        tilt += rate * 0.001;
        wheel += velocity * 0.001;
        fallen = fabs(tilt) > PI / 3;
        tilts.push_back(tilt);
        rates.push_back(rate);
    }
};
#endif
