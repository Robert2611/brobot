#include <unity.h>
#include "DriveControl.h"
#include "Pendulum.h"

static Brobot *brobot;
static DriveControl *control;

void setUp()
{
    fakeArduino() = FakeArduino();
    brobot = new Brobot(100);
    brobot->begin();
    control = new DriveControl();
    control->begin(brobot);
}

void tearDown()
{
    delete control;
    delete brobot;
}

// velocity after driving with the given commands, NAN: source does not send
static float drive(float remote, float phone, float seconds = 8)
{
    static Pendulum pendulum;
    pendulum = Pendulum();
    for (int i = 0; i < seconds * 100; i++)
    {
        if (i % 10 == 0 && !std::isnan(remote))
            control->command(DriveSource::Remote, remote, 0);
        if (i % 10 == 0 && !std::isnan(phone))
            control->command(DriveSource::Phone, phone, 0);
        control->update(0);
        pendulum.step(*brobot);
    }
    TEST_ASSERT_FALSE(pendulum.fallen);
    return brobot->getVelocity();
}

static void test_stands_without_command()
{
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0, drive(NAN, NAN));
}

static void test_each_source_can_drive()
{
    TEST_ASSERT_FLOAT_WITHIN(0.05, 1, drive(1, NAN));
    TEST_ASSERT_FLOAT_WITHIN(0.05, -1, drive(NAN, -1));
}

static void test_phone_drives_while_remote_is_released()
{
    TEST_ASSERT_FLOAT_WITHIN(0.05, 1, drive(0, 1));
}

static void test_remote_has_priority()
{
    TEST_ASSERT_FLOAT_WITHIN(0.05, -1, drive(-1, 1));
}

static void test_slow_driving()
{
    TEST_ASSERT_FLOAT_WITHIN(0.02, 0.08, drive(NAN, 0.08));
}

static void test_values_are_limited()
{
    TEST_ASSERT_FLOAT_WITHIN(0.05, 1, drive(NAN, 20));
}

static void test_stops_when_source_is_lost()
{
    drive(NAN, 1);
    TEST_ASSERT_FLOAT_WITHIN(0.05, 0, drive(NAN, NAN));
}

static void test_phone_takes_over_when_remote_is_lost()
{
    drive(-1, 1);
    TEST_ASSERT_FLOAT_WITHIN(0.05, 1, drive(NAN, 1));
}

static void test_invalid_values_are_ignored()
{
    control->command(DriveSource::Phone, NAN, 0);
    control->command(DriveSource::Phone, 0, INFINITY);
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0, drive(NAN, NAN, 1));
}

static int directionPin(int pin)
{
    fakeArduino().nowMicros += 10000;
    control->update(0);
    // until the final speed is reached
    for (int i = 0; i < 120; i++)
        brobot->updateSpeed(0, 0);
    for (int i = 0; i < 10000; i++)
    {
        brobot->updateMotors();
        fakeArduino().nowMicros += 1;
    }
    return fakeArduino().pins[pin];
}

static void test_turning()
{
    waitForStart(*brobot);
    control->command(DriveSource::Phone, 0, 1);
    TEST_ASSERT_EQUAL(LOW, directionPin(15));
    TEST_ASSERT_EQUAL(HIGH, directionPin(32));
    control->command(DriveSource::Phone, 0, -1);
    TEST_ASSERT_EQUAL(HIGH, directionPin(15));
    TEST_ASSERT_EQUAL(LOW, directionPin(32));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_stands_without_command);
    RUN_TEST(test_each_source_can_drive);
    RUN_TEST(test_phone_drives_while_remote_is_released);
    RUN_TEST(test_remote_has_priority);
    RUN_TEST(test_slow_driving);
    RUN_TEST(test_values_are_limited);
    RUN_TEST(test_stops_when_source_is_lost);
    RUN_TEST(test_phone_takes_over_when_remote_is_lost);
    RUN_TEST(test_invalid_values_are_ignored);
    RUN_TEST(test_turning);
    return UNITY_END();
}
