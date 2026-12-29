// Simulation of the robot with the original code of the controller, see README.md
#include "Paths.h"
#include "Pendulum.h"
#include "WebProtocol.h"
#include <cstdio>
#include <map>

typedef std::map<std::string, double> Options;

// all values that can be changed on the command line, name=value
static Options options = {
    {"kp", DEFAULT_ANGLE_KP}, {"kd", DEFAULT_ANGLE_KD}, {"vkp", DEFAULT_VELOCITY_KP},
    {"vki", DEFAULT_VELOCITY_KI}, {"vimax", DEFAULT_VELOCITY_I_MAX}, {"cutoff", DEFAULT_CUTTOFF_FREQUENCY},
    // model of the robot, results of evaluate.py
    {"gravity", Pendulum().gravityGain}, {"drive", Pendulum().driveGain}, {"delay", Pendulum().delayMillis},
    // errors, see Pendulum.h: degree, degree/s
    {"gyro", 1}, {"wheel", 1}, {"offset", 0}, {"noise", 2}, {"sway", 0}, {"track", WHEEL_DISTANCE_CM},
    // tilt at the start in degree
    {"tilt", 2}};

struct Setup
{
    Brobot brobot{100};
    DriveControl control;
    WebProtocol protocol;
    Pendulum robot;

    explicit Setup(Options o = options)
    {
        fakeArduino() = FakeArduino();
        srand(1);
        brobot.begin();
        control.begin(&brobot);
        protocol.begin(&brobot, &control);
        const std::pair<const char *, const char *> settings[] = {
            {"a_kp", "kp"}, {"a_kd", "kd"}, {"v_kp", "vkp"}, {"v_ki", "vki"}, {"v_imax", "vimax"}, {"a_f", "cutoff"}};
        for (const auto &setting : settings)
            protocol.handleMessage(("s " + std::string(setting.first) + " " + std::to_string(o[setting.second])).c_str());
        robot.gravityGain = o["gravity"];
        robot.driveGain = o["drive"];
        robot.delayMillis = o["delay"];
        robot.gyroScale = o["gyro"];
        robot.wheelScale = o["wheel"];
        robot.angleOffset = o["offset"] * PI / 180;
        robot.gyroNoise = o["noise"] * PI / 180;
        robot.sway = o["sway"] * PI / 180;
        robot.trackWidth = o["track"];
        robot.tilt = o["tilt"] * PI / 180;
    }

    void step()
    {
        control.update(brobot.getHeading());
        robot.step(brobot);
    }
};

// 20s standing, the values are measured during the last 10s
static void stand(const Options &o, const char *name)
{
    Setup setup(o);
    double maxTilt = 0, maxVelocity = 0, minPosition = 1e9, maxPosition = -1e9;
    for (int i = 0; i < 2000; i++)
    {
        setup.step();
        // the motors are switched off at MAX_ANGLE
        if (!setup.brobot.isBalancing())
        {
            printf("%-32s falls after %.1fs\n", name, i * 0.01);
            return;
        }
        if (i < 1000)
            continue;
        double position = setup.robot.wheel * PI * WHEEL_DIAMETER_CM;
        maxTilt = fmax(maxTilt, fabs(setup.robot.tilt) * 180 / PI);
        maxVelocity = fmax(maxVelocity, fabs(setup.brobot.getVelocity()));
        minPosition = fmin(minPosition, position);
        maxPosition = fmax(maxPosition, position);
    }
    printf("%-32s tilt %4.1f deg  velocity %4.2f rev/s  range %5.1f cm\n", name, maxTilt, maxVelocity,
           maxPosition - minPosition);
}

static void sweep(const char *option, std::initializer_list<double> values)
{
    for (double value : values)
    {
        Options o = options;
        o[option] = value;
        char name[40];
        snprintf(name, sizeof(name), "%s=%g", option, value);
        stand(o, name);
    }
}

static void robustness()
{
    stand(options, "as given");
    sweep("delay", {8, 15, 20, 25, 30, 40, 50});
    sweep("gyro", {-1, 0.06, 0.17, 0.25, 0.5, 2, 4});
    sweep("wheel", {0.125, 0.25, 0.5, 2});
    sweep("offset", {1, 3, 6});
    sweep("noise", {0, 5, 20});
    sweep("tilt", {5, 10, 20});
}

static void program(const std::string &message)
{
    Setup setup;
    setup.robot.simulateMotors = true;
    for (int i = 0; i < 300; i++)
        setup.step();
    const Pendulum start = setup.robot;
    setup.protocol.handleMessage(message.c_str());
    int steps = 0;
    while (setup.control.program.getState() == DriveProgram::State::Running && steps < 20000)
    {
        if (steps++ % 100 == 0)
            setup.protocol.handleMessage("?");
        setup.step();
    }
    printf("%-14s %5.1fs  state %d  distance to start %5.1fcm  rotation %6.1f deg\n", message.c_str(), steps * 0.01,
           (int)setup.control.program.getState(), hypot(setup.robot.x - start.x, setup.robot.y - start.y),
           (setup.robot.heading - start.heading) * 180 / PI);
}

// follows all example paths, the result is the largest distance to the path
static void paths()
{
    for (const auto &example : examplePaths())
    {
        Setup setup;
        setup.robot.simulateMotors = true;
        for (int i = 0; i < 300; i++)
            setup.step();
        const Pendulum start = setup.robot;
        sendPath(setup.protocol, example.second);
        Path driven;
        int steps = 0;
        while (setup.control.program.getState() == DriveProgram::State::Running && steps < 20000)
        {
            if (steps++ % 100 == 0)
                setup.protocol.handleMessage("?");
            setup.step();
            double x = setup.robot.x - start.x, y = setup.robot.y - start.y;
            driven.push_back({(float)(x * cos(start.heading) + y * sin(start.heading)),
                              (float)(y * cos(start.heading) - x * sin(start.heading))});
        }
        printf("%-14s %5.1fs  state %d  largest error %4.1fcm\n", example.first.c_str(), steps * 0.01,
               (int)setup.control.program.getState(), difference(example.second, driven));
    }
}

static void record()
{
    Setup setup;
    for (int i = 0; i < 300; i++)
        setup.step();
    setup.protocol.handleMessage("r");
    while (setup.brobot.recorder.getState() == Recorder::State::Running)
        setup.step();
    char buffer[1000];
    size_t offset = 0;
    while (size_t length = setup.brobot.recorder.readCsv(buffer, sizeof(buffer), offset))
    {
        fwrite(buffer, 1, length, stdout);
        offset += length;
    }
}

int main(int count, char **arguments)
{
    std::string command = count > 1 ? arguments[1] : "";
    for (int i = 2; i < count; i++)
    {
        std::string argument = arguments[i];
        size_t equal = argument.find('=');
        if (equal == std::string::npos || !options.count(argument.substr(0, equal)))
        {
            fprintf(stderr, "unknown option %s\n", arguments[i]);
            return 1;
        }
        options[argument.substr(0, equal)] = atof(argument.c_str() + equal + 1);
    }
    if (command == "stand")
        stand(options, "as given");
    else if (command == "robustness")
        robustness();
    else if (command == "programs")
        for (const char *message : {"p line 50", "p turn 90", "p turn 360", "p square 50", "p triangle 50", "p return 50", "p dance"})
            program(message);
    else if (command == "paths")
        paths();
    else if (command == "record")
        record();
    else
    {
        fprintf(stderr, "usage: program stand|robustness|programs|paths|record [name=value ...]\noptions:");
        for (const auto &option : options)
            fprintf(stderr, " %s=%g", option.first.c_str(), option.second);
        fprintf(stderr, "\n");
        return 1;
    }
    return 0;
}
