#include <unity.h>
#include "Configuration.h"
#include "Motor.h"

static const int STEP = PIN_M1_STEP;
static const int DIR = PIN_M1_DIR;
static int steps;

void setUp()
{
    fakeArduino() = FakeArduino();
    steps = 0;
    fakeArduino().onWrite = [](int pin, int level) {
        if (pin == STEP && level == HIGH && fakeArduino().pins[STEP] == LOW)
            steps++;
    };
    Motor::setMicrosteps(4);
}
void tearDown() {}

static void run(Motor &motor, uint32_t durationMicros)
{
    uint32_t start = fakeArduino().nowMicros;
    while (fakeArduino().nowMicros - start < durationMicros)
    {
        motor.update();
        fakeArduino().nowMicros += 1;
    }
}

static void checkMicrosteps(int requested, int expected, int m0, int m1, int m2)
{
    Motor::setMicrosteps(requested);
    TEST_ASSERT_EQUAL(expected, Motor::microsteps);
    TEST_ASSERT_EQUAL(m0, fakeArduino().pins[PIN_MICROSTEP_0]);
    TEST_ASSERT_EQUAL(m1, fakeArduino().pins[PIN_MICROSTEP_1]);
    TEST_ASSERT_EQUAL(m2, fakeArduino().pins[PIN_MICROSTEP_2]);
}

static void test_microstep_pins()
{
    checkMicrosteps(1, 1, 0, 0, 0);
    checkMicrosteps(2, 2, 1, 0, 0);
    checkMicrosteps(4, 4, 0, 1, 0);
    checkMicrosteps(8, 8, 1, 1, 0);
    checkMicrosteps(16, 16, 0, 0, 1);
    checkMicrosteps(32, 32, 1, 0, 1);
}

static void test_invalid_microsteps_are_rounded_down()
{
    checkMicrosteps(7, 4, 0, 1, 0);
}

static void test_no_steps_before_speed_is_set()
{
    Motor motor(STEP, DIR);
    run(motor, 100000);
    TEST_ASSERT_EQUAL(0, steps);
}

static void test_step_rate()
{
    Motor motor(STEP, DIR);
    motor.setSpeed(1);
    run(motor, 1000000);
    // 200 full steps with 4 microsteps
    TEST_ASSERT_INT_WITHIN(5, 800, steps);
    TEST_ASSERT_EQUAL(steps, motor.position);
}

static void test_zero_speed_stops()
{
    Motor motor(STEP, DIR);
    motor.setSpeed(1);
    run(motor, 100000);
    motor.setSpeed(0);
    steps = 0;
    run(motor, 100000);
    TEST_ASSERT_EQUAL(0, steps);
}

static void test_direction()
{
    Motor motor(STEP, DIR);
    motor.setSpeed(1);
    run(motor, 100000);
    TEST_ASSERT_EQUAL(HIGH, fakeArduino().pins[DIR]);
    motor.setSpeed(-1);
    run(motor, 200000);
    TEST_ASSERT_EQUAL(LOW, fakeArduino().pins[DIR]);
    TEST_ASSERT_INT_WITHIN(3, -80, motor.position);
}

static void test_micros_overflow_while_standing()
{
    Motor motor(STEP, DIR);
    fakeArduino().nowMicros = UINT32_MAX - 100000;
    motor.setSpeed(1);
    run(motor, 50000);
    motor.setSpeed(0);
    run(motor, 100000);
    motor.setSpeed(1);
    steps = 0;
    run(motor, 1000000);
    TEST_ASSERT_INT_WITHIN(5, 800, steps);
}

static void test_direction_changes_twice_between_steps()
{
    Motor motor(STEP, DIR);
    motor.setSpeed(-1);
    run(motor, 10000);
    long before = motor.position;
    motor.setSpeed(1);
    motor.setSpeed(-1);
    run(motor, 10000);
    TEST_ASSERT_EQUAL(LOW, fakeArduino().pins[DIR]);
    TEST_ASSERT_LESS_THAN(before, motor.position);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_microstep_pins);
    RUN_TEST(test_invalid_microsteps_are_rounded_down);
    RUN_TEST(test_no_steps_before_speed_is_set);
    RUN_TEST(test_step_rate);
    RUN_TEST(test_zero_speed_stops);
    RUN_TEST(test_direction);
    RUN_TEST(test_micros_overflow_while_standing);
    RUN_TEST(test_direction_changes_twice_between_steps);
    return UNITY_END();
}
