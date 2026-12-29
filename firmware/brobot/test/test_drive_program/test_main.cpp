#include <unity.h>
#include "Pendulum.h"
#include "WebProtocol.h"

typedef DriveProgram::State State;

static Brobot *brobot;
static DriveControl *control;
static Pendulum pendulum;
static WebProtocol protocol;
// direction of the sensor and its start value
static double yawFactor, yawOffset;
static double maxX, maxY;
// false: calculate the rotation from the steps
static bool useGyro;

static void run(double seconds, bool connected = true)
{
    for (int i = 0; i < seconds * 100 && !pendulum.fallen; i++)
    {
        if (connected && i % 100 == 0)
            protocol.handleMessage("?");
        control->update(useGyro ? remainder(yawOffset + yawFactor * pendulum.heading, 2 * PI) : brobot->getHeading());
        pendulum.step(*brobot);
        maxX = fmax(maxX, pendulum.x);
        maxY = fmax(maxY, pendulum.y);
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
    useGyro = true;
    yawFactor = 1;
    yawOffset = 0;
    maxX = maxY = 0;
    run(0.5);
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

static void checkStanding()
{
    TEST_ASSERT_FALSE(pendulum.fallen);
    TEST_ASSERT_FLOAT_WITHIN(0.03, 0, brobot->getVelocity());
}

static void test_line()
{
    protocol.handleMessage("p line 50");
    checkState(State::Running);
    run(20);
    checkState(State::Done);
    checkStanding();
    TEST_ASSERT_FLOAT_WITHIN(1.5, 50, pendulum.x);
    TEST_ASSERT_FLOAT_WITHIN(0.5, 0, pendulum.y);
}

static void test_line_backward()
{
    protocol.handleMessage("p line -30");
    run(20);
    checkState(State::Done);
    TEST_ASSERT_FLOAT_WITHIN(1.5, -30, pendulum.x);
}

static void test_turn_in_both_directions()
{
    protocol.handleMessage("p turn 90");
    run(15);
    checkState(State::Done);
    TEST_ASSERT_FLOAT_WITHIN(2, 90, pendulum.heading * 180 / PI);
    protocol.handleMessage("p turn -180");
    run(25);
    checkState(State::Done);
    TEST_ASSERT_FLOAT_WITHIN(2, -90, pendulum.heading * 180 / PI);
    TEST_ASSERT_FLOAT_WITHIN(1.5, 0, hypot(pendulum.x, pendulum.y));
}

static void checkSquare(double trackWidth)
{
    pendulum.trackWidth = trackWidth;
    // jump from 180 to -180 degree during the program
    yawOffset = 2.5;
    protocol.handleMessage("p square 50");
    run(90);
    checkState(State::Done);
    checkStanding();
    TEST_ASSERT_FLOAT_WITHIN(2.5, 50, maxX);
    TEST_ASSERT_FLOAT_WITHIN(2.5, 50, maxY);
    TEST_ASSERT_FLOAT_WITHIN(3, 0, hypot(pendulum.x, pendulum.y));
    TEST_ASSERT_FLOAT_WITHIN(2, 360, pendulum.heading * 180 / PI);
}

// the distance between the wheels has not to be known
static void test_square() { checkSquare(15); }
static void test_square_narrow() { checkSquare(8); }
static void test_square_wide() { checkSquare(25); }

static void test_joystick_cancels()
{
    protocol.handleMessage("p line 200");
    run(3);
    checkState(State::Running);
    control->command(DriveSource::Remote, -0.3, 0);
    run(0.05);
    checkState(State::Canceled);
    run(5);
    // does not continue after the joystick is released
    checkState(State::Canceled);
    checkStanding();
}

static void test_stop_button()
{
    protocol.handleMessage("p line 200");
    run(3);
    protocol.handleMessage("p stop");
    run(5);
    checkState(State::Canceled);
    checkStanding();
}

static void test_stops_when_phone_is_lost()
{
    protocol.handleMessage("p line 200");
    run(8, false);
    checkState(State::ConnectionLost);
    checkStanding();
}

static void test_fall_cancels()
{
    protocol.handleMessage("p line 200");
    run(2);
    brobot->updateSpeed(1, 0);
    control->update(0);
    checkState(State::Fallen);
}

static void test_wrong_yaw_direction_is_detected()
{
    yawFactor = -1;
    protocol.handleMessage("p turn 90");
    run(10);
    checkState(State::WrongDirection);
    checkStanding();
    TEST_ASSERT_LESS_THAN_FLOAT(60, fabs(pendulum.heading * 180 / PI));
}

static void test_invalid_programs_are_rejected()
{
    const char *messages[] = {"p", "p line", "p line nan", "p line 1000", "p turn 1000", "p square -5",
                              "p square 0", "p triangle 0", "p triangle nan", "p return -5",
                              "p return 1000", "p unknown 5"};
    for (const char *message : messages)
        TEST_ASSERT_EQUAL_STRING("!0", protocol.handleMessage(message).substr(0, 2).c_str());
}

static void test_joystick_works_after_program()
{
    protocol.handleMessage("p line 20");
    run(20);
    checkState(State::Done);
    for (int i = 0; i < 30; i++)
    {
        control->command(DriveSource::Phone, 1, 0);
        run(0.1);
    }
    TEST_ASSERT_GREATER_THAN_FLOAT(40, pendulum.x);
    double released = pendulum.x;
    run(8);
    // stays where the joystick was released
    TEST_ASSERT_FLOAT_WITHIN(25, released, pendulum.x);
    TEST_ASSERT_GREATER_THAN_FLOAT(40, pendulum.x);
    checkStanding();
}

static void test_square_while_swaying()
{
    // about +-2.5cm, the robot never stands still
    pendulum.sway = 2 * PI / 180;
    run(3);
    double startX = pendulum.x, startY = pendulum.y, startHeading = pendulum.heading;
    protocol.handleMessage("p square 50");
    run(40);
    checkState(State::Done);
    TEST_ASSERT_FALSE(pendulum.fallen);
    TEST_ASSERT_FLOAT_WITHIN(8, 0, hypot(pendulum.x - startX, pendulum.y - startY));
    TEST_ASSERT_FLOAT_WITHIN(6, 360, (pendulum.heading - startHeading) * 180 / PI);
    TEST_ASSERT_FLOAT_WITHIN(8, 50, maxX);
    TEST_ASSERT_FLOAT_WITHIN(8, 50, maxY);
}

static void test_turn_by_steps()
{
    useGyro = false;
    pendulum.trackWidth = WHEEL_DISTANCE_CM;
    protocol.handleMessage("p turn 90");
    run(1);
    TEST_ASSERT_FLOAT_WITHIN(4, 90, pendulum.heading * 180 / PI);
    run(2);
    checkState(State::Done);
    checkStanding();
    TEST_ASSERT_FLOAT_WITHIN(2, 90, pendulum.heading * 180 / PI);
}

static void test_square_by_steps()
{
    useGyro = false;
    checkSquare(WHEEL_DISTANCE_CM);
}

static void checkBackAtStart()
{
    checkState(State::Done);
    checkStanding();
    TEST_ASSERT_FLOAT_WITHIN(3, 0, hypot(pendulum.x, pendulum.y));
}

static void test_triangle()
{
    useGyro = false;
    pendulum.trackWidth = WHEEL_DISTANCE_CM;
    protocol.handleMessage("p triangle 50");
    run(25);
    checkBackAtStart();
    TEST_ASSERT_FLOAT_WITHIN(2, 360, pendulum.heading * 180 / PI);
    TEST_ASSERT_FLOAT_WITHIN(2.5, 50, maxX);
    TEST_ASSERT_FLOAT_WITHIN(2.5, 43.3, maxY);
}

static void test_return()
{
    useGyro = false;
    pendulum.trackWidth = WHEEL_DISTANCE_CM;
    protocol.handleMessage("p return 50");
    run(20);
    checkBackAtStart();
    TEST_ASSERT_FLOAT_WITHIN(2, 360, pendulum.heading * 180 / PI);
    TEST_ASSERT_FLOAT_WITHIN(2.5, 50, maxX);
}

static void test_dance()
{
    useGyro = false;
    pendulum.trackWidth = WHEEL_DISTANCE_CM;
    protocol.handleMessage("p dance");
    double left = 0, right = 0;
    int changes = 0;
    for (int i = 0; i < 80; i++)
    {
        double before = pendulum.heading;
        run(0.1);
        left = fmin(left, pendulum.heading);
        right = fmax(right, pendulum.heading);
        changes += (before > 0) != (pendulum.heading > 0);
    }
    checkBackAtStart();
    TEST_ASSERT_FLOAT_WITHIN(5, -35, left * 180 / PI);
    TEST_ASSERT_FLOAT_WITHIN(5, 35, right * 180 / PI);
    TEST_ASSERT_GREATER_OR_EQUAL(6, changes);
    TEST_ASSERT_FLOAT_WITHIN(2, 0, pendulum.heading * 180 / PI);
}

static void test_square_without_pauses()
{
    useGyro = false;
    pendulum.trackWidth = WHEEL_DISTANCE_CM;
    pendulum.sway = 1 * PI / 180;
    protocol.handleMessage("p square 50");
    // 200cm with 22cm/s are 9s
    run(17);
    checkState(State::Done);
    TEST_ASSERT_FLOAT_WITHIN(5, 360, pendulum.heading * 180 / PI);
}

static void test_wheel_distance_can_be_changed()
{
    useGyro = false;
    pendulum.trackWidth = 12.5;
    protocol.handleMessage("s wheels 12.5");
    protocol.handleMessage("p turn 180");
    run(4);
    checkState(State::Done);
    TEST_ASSERT_FLOAT_WITHIN(2, 180, pendulum.heading * 180 / PI);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_line);
    RUN_TEST(test_line_backward);
    RUN_TEST(test_turn_in_both_directions);
    RUN_TEST(test_square);
    RUN_TEST(test_square_narrow);
    RUN_TEST(test_square_wide);
    RUN_TEST(test_joystick_cancels);
    RUN_TEST(test_stop_button);
    RUN_TEST(test_stops_when_phone_is_lost);
    RUN_TEST(test_fall_cancels);
    RUN_TEST(test_wrong_yaw_direction_is_detected);
    RUN_TEST(test_invalid_programs_are_rejected);
    RUN_TEST(test_joystick_works_after_program);
    RUN_TEST(test_square_while_swaying);
    RUN_TEST(test_turn_by_steps);
    RUN_TEST(test_square_by_steps);
    RUN_TEST(test_triangle);
    RUN_TEST(test_return);
    RUN_TEST(test_dance);
    RUN_TEST(test_square_without_pauses);
    RUN_TEST(test_wheel_distance_can_be_changed);
    return UNITY_END();
}
