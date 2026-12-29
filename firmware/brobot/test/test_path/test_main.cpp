#include <unity.h>
#include "Paths.h"
#include "Pendulum.h"

typedef DriveProgram::State State;

static Brobot *brobot;
static DriveControl *control;
static Pendulum pendulum;
static WebProtocol protocol;
static Path driven;

static void run(double seconds)
{
    for (int i = 0; i < seconds * 100 && !pendulum.fallen; i++)
    {
        if (i % 100 == 0)
            protocol.handleMessage("?");
        control->update(brobot->getHeading());
        pendulum.step(*brobot);
        driven.push_back({(float)pendulum.x, (float)pendulum.y});
    }
}

void setUp()
{
    fakeArduino() = FakeArduino();
    brobot = new Brobot(100);
    brobot->begin();
    control = new DriveControl();
    control->begin(brobot);
    protocol.begin(brobot, control);
    pendulum = Pendulum();
    pendulum.simulateMotors = true;
    pendulum.trackWidth = WHEEL_DISTANCE_CM;
    run(0.5);
    driven.clear();
}

void tearDown()
{
    delete control;
    delete brobot;
}

static void checkState(State expected)
{
    TEST_ASSERT_EQUAL((int)expected, (int)control->program.getState());
}

static void checkPath(const char *name, double tolerance, double sway = 0)
{
    const Path path = examplePaths()[name];
    pendulum.sway = sway * PI / 180;
    sendPath(protocol, path);
    checkState(State::Running);
    run(20);
    checkState(State::Done);
    TEST_ASSERT_FALSE(pendulum.fallen);
    TEST_ASSERT_LESS_THAN_FLOAT(tolerance, difference(path, driven));
    // stays at the end
    TEST_ASSERT_FLOAT_WITHIN(2 + 2 * sway, 0, hypot(pendulum.x - path.back().forward, pendulum.y - path.back().right));
    TEST_ASSERT_EQUAL_FLOAT(1, control->program.getPathProgress());
}

static void test_circle() { checkPath("circle", 1); }
static void test_small_circle() { checkPath("small circle", 1); }
static void test_eight() { checkPath("eight", 2); }
static void test_wave() { checkPath("wave", 1.5); }
static void test_backward() { checkPath("backward", 1); }
// cuts sharp corners a bit
static void test_corners() { checkPath("corners", 5); }
static void test_back_and_forth() { checkPath("back and forth", 5); }
static void test_eight_while_swaying() { checkPath("eight", 3, 1); }

static void test_joystick_cancels()
{
    sendPath(protocol, examplePaths()["circle"]);
    run(3);
    float progress = control->program.getPathProgress();
    TEST_ASSERT_TRUE(progress > 0.1 && progress < 0.8);
    control->command(DriveSource::Phone, 0, 0.5);
    run(0.05);
    checkState(State::Canceled);
}

static void test_other_programs_work_after_path()
{
    sendPath(protocol, examplePaths()["circle"]);
    run(2);
    protocol.handleMessage("p stop");
    run(3);
    double x = pendulum.x, y = pendulum.y;
    protocol.handleMessage("p line 30");
    run(10);
    checkState(State::Done);
    TEST_ASSERT_FLOAT_WITHIN(2, 30, hypot(pendulum.x - x, pendulum.y - y));
}

static void test_same_path_again()
{
    Path path = examplePaths()["circle"];
    sendPath(protocol, path);
    run(15);
    checkState(State::Done);
    // the points are still stored
    protocol.handleMessage("p path 121");
    checkState(State::Running);
    run(15);
    checkState(State::Done);
    TEST_ASSERT_LESS_THAN_FLOAT(2, difference(path, driven));
}

static void test_points_are_counted()
{
    TEST_ASSERT_EQUAL_STRING("w 2", protocol.handleMessage("w 0 0 0 10 0").c_str());
    TEST_ASSERT_EQUAL_STRING("w 3", protocol.handleMessage("w 2 20 5.5").c_str());
    // sent twice or a missing part
    TEST_ASSERT_EQUAL_STRING("w 3", protocol.handleMessage("w 2 20 5.5").c_str());
    TEST_ASSERT_EQUAL_STRING("w 3", protocol.handleMessage("w 7 20 5.5").c_str());
    TEST_ASSERT_EQUAL_STRING("w 3", protocol.handleMessage("w -1 20 5.5").c_str());
    TEST_ASSERT_EQUAL_STRING("", protocol.handleMessage("w").c_str());
    protocol.handleMessage("p path 4");
    checkState(State::Idle);
    protocol.handleMessage("p path 3");
    checkState(State::Running);
}

static void test_too_many_points()
{
    for (int i = 0; i < 300; i++)
        protocol.handleMessage(("w " + std::to_string(i) + " " + std::to_string(i) + " 0").c_str());
    protocol.handleMessage("p path 300");
    checkState(State::Idle);
    protocol.handleMessage("p path 250");
    checkState(State::Running);
}

static void test_invalid_paths()
{
    // the last one: long, but always at the same position
    const char *paths[][2] = {{"w 0", "p path 0"}, {"w 0 0 0", "p path 1"}, {"w 0 0 0 nan 0", "p path 2"},
                              {"w 0 0 0 inf 0", "p path 2"}, {"w 0 0 0 9999 0", "p path 2"}, {"w 0 5 5 5 5", "p path 2"},
                              {"w 0 0 0 .04 0 0 0 .04 0 0 0 .04 0 0 0 .04 0", "p path 8"}, {"w 0 0 0 9 0", "p path -1"}};
    for (const auto &path : paths)
    {
        protocol.handleMessage(path[0]);
        protocol.handleMessage(path[1]);
        checkState(State::Idle);
    }
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_circle);
    RUN_TEST(test_small_circle);
    RUN_TEST(test_eight);
    RUN_TEST(test_wave);
    RUN_TEST(test_backward);
    RUN_TEST(test_corners);
    RUN_TEST(test_back_and_forth);
    RUN_TEST(test_eight_while_swaying);
    RUN_TEST(test_joystick_cancels);
    RUN_TEST(test_other_programs_work_after_path);
    RUN_TEST(test_same_path_again);
    RUN_TEST(test_points_are_counted);
    RUN_TEST(test_too_many_points);
    RUN_TEST(test_invalid_paths);
    return UNITY_END();
}
