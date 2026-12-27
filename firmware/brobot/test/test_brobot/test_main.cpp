#include <unity.h>
#include "Brobot.h"
#include "Pendulum.h"

static const float DEGREE = PI / 180;

void setUp() { fakeArduino() = FakeArduino(); }
void tearDown() {}

static void test_balances_after_tilt()
{
    Brobot brobot(100);
    brobot.begin();
    Pendulum pendulum;
    pendulum.tilt = 5 * DEGREE;
    pendulum.run(brobot, 8);
    TEST_ASSERT_FALSE(pendulum.fallen);
    TEST_ASSERT_FLOAT_WITHIN(0.2 * DEGREE, 0, pendulum.tilt);
    TEST_ASSERT_FLOAT_WITHIN(0.02, 0, brobot.getVelocity());
}

static void test_survives_push()
{
    Brobot brobot(100);
    brobot.begin();
    Pendulum pendulum;
    pendulum.run(brobot, 1);
    pendulum.rate = 1;
    pendulum.run(brobot, 8);
    TEST_ASSERT_FALSE(pendulum.fallen);
    TEST_ASSERT_FLOAT_WITHIN(0.2 * DEGREE, 0, pendulum.tilt);
}

static void test_reaches_velocity_setpoint()
{
    Brobot brobot(100);
    brobot.begin();
    Pendulum pendulum;
    pendulum.run(brobot, 1);
    brobot.setVelocitySetpoint(MAX_VELOCITY_SETPOINT);
    pendulum.run(brobot, 8);
    TEST_ASSERT_FALSE(pendulum.fallen);
    TEST_ASSERT_FLOAT_WITHIN(0.05, MAX_VELOCITY_SETPOINT, brobot.getVelocity());
}

static void test_velocity_is_limited()
{
    Brobot brobot(100);
    brobot.begin();
    for (int i = 0; i < 500; i++)
    {
        fakeArduino().nowMicros += 10000;
        brobot.updateSpeed(-20 * DEGREE, 0);
        TEST_ASSERT_TRUE(fabs(brobot.getVelocity()) <= MAX_VELOCITY);
    }
}

static int countSteps(Brobot &brobot, int stepPin)
{
    int steps = 0;
    fakeArduino().onWrite = [&](int pin, int level) { steps += pin == stepPin && level == HIGH; };
    for (int i = 0; i < 100000; i++)
    {
        brobot.updateMotors();
        fakeArduino().nowMicros += 1;
    }
    fakeArduino().onWrite = nullptr;
    return steps;
}

static void test_motors_stop_when_tilted_too_far()
{
    Brobot brobot(100);
    brobot.begin();
    for (int i = 0; i < 100; i++)
    {
        fakeArduino().nowMicros += 10000;
        brobot.updateSpeed(-10 * DEGREE, 0);
    }
    TEST_ASSERT_GREATER_THAN(0, countSteps(brobot, 16));
    for (int i = 0; i < 100; i++)
    {
        fakeArduino().nowMicros += 10000;
        brobot.updateSpeed(-40 * DEGREE, 0);
    }
    TEST_ASSERT_EQUAL(0, countSteps(brobot, 16));
    TEST_ASSERT_EQUAL(0, countSteps(brobot, 33));
}

static void test_turning_uses_opposite_wheel_speeds()
{
    Brobot brobot(100);
    brobot.begin();
    waitForStart(brobot);
    brobot.setTurnSpeed(1);
    // the wheels accelerate slowly
    brobot.updateSpeed(0, 0);
    TEST_ASSERT_LESS_THAN(5, countSteps(brobot, 16));
    for (int i = 0; i < 100; i++)
        brobot.updateSpeed(0, 0);
    fakeArduino().nowMicros += 10000;
    int steps1 = countSteps(brobot, 16);
    int steps2 = countSteps(brobot, 33);
    TEST_ASSERT_INT_WITHIN(2, 40, steps1);
    TEST_ASSERT_INT_WITHIN(2, 40, steps2);
    TEST_ASSERT_EQUAL(LOW, fakeArduino().pins[15]);
    TEST_ASSERT_EQUAL(HIGH, fakeArduino().pins[32]);
}

static void test_jitter_has_no_influence()
{
    Brobot exact(100);
    exact.begin();
    Brobot jitter(100);
    jitter.begin();
    waitForStart(exact);
    waitForStart(jitter);
    for (int i = 0; i < 50; i++)
    {
        float angle = 2 * DEGREE * sin(i * 0.3);
        float rate = 60 * DEGREE * cos(i * 0.3);
        fakeArduino().nowMicros = 1000000 + i * 10000;
        exact.updateSpeed(angle, rate);
        fakeArduino().nowMicros += (i % 2) * 1000;
        jitter.updateSpeed(angle, rate);
        TEST_ASSERT_FLOAT_WITHIN(1e-6, exact.getVelocity(), jitter.getVelocity());
    }
}

static void test_restarts_from_standstill_after_fall()
{
    Brobot brobot(100);
    brobot.begin();
    for (int i = 0; i < 100; i++)
        brobot.updateSpeed(-10 * DEGREE, 0);
    TEST_ASSERT_GREATER_THAN_FLOAT(1, brobot.getVelocity());
    for (int i = 0; i < 100; i++)
        brobot.updateSpeed(-40 * DEGREE, 0);
    TEST_ASSERT_EQUAL_FLOAT(0, brobot.getVelocity());
    // erect the robot slowly
    float angle = -40;
    while (brobot.getVelocity() == 0 && angle < 0)
    {
        angle += 0.5;
        brobot.updateSpeed(angle * DEGREE, 0);
    }
    TEST_ASSERT_LESS_THAN_FLOAT(0, angle);
    TEST_ASSERT_LESS_THAN_FLOAT(0.7, fabs(brobot.getVelocity()));
}

static void test_too_high_cutoff_is_limited()
{
    Brobot brobot(100);
    brobot.begin();
    brobot.setCutOffFrequency(60);
    Pendulum pendulum;
    pendulum.tilt = 2 * DEGREE;
    pendulum.run(brobot, 8);
    TEST_ASSERT_FALSE(pendulum.fallen);
    TEST_ASSERT_FLOAT_WITHIN(0.2 * DEGREE, 0, pendulum.tilt);
}

static void test_tolerates_dead_time()
{
    Brobot brobot(100);
    brobot.begin();
    Pendulum pendulum;
    pendulum.delayMillis = 22;
    pendulum.tilt = 2 * DEGREE;
    pendulum.run(brobot, 10);
    TEST_ASSERT_FALSE(pendulum.fallen);
    TEST_ASSERT_FLOAT_WITHIN(0.3 * DEGREE, 0, pendulum.tilt);
}

static void test_motors_stay_off_on_its_head()
{
    Brobot brobot(100);
    brobot.begin();
    // DMP reports an upright robot, the accelerometer the opposite
    for (int i = 0; i < 1000; i++)
    {
        brobot.updateSpeed(3 * DEGREE * sin(i), sin(i), 175 * DEGREE);
        TEST_ASSERT_FALSE(brobot.isBalancing());
        TEST_ASSERT_EQUAL_FLOAT(0, brobot.getVelocity());
    }
    TEST_ASSERT_EQUAL(0, countSteps(brobot, 16));
}

static void test_contradiction_stops_motors()
{
    Brobot brobot(100);
    brobot.begin();
    Pendulum pendulum;
    pendulum.run(brobot, 1);
    TEST_ASSERT_TRUE(brobot.isBalancing());
    // short peaks are normal
    for (int i = 0; i < 10; i++)
        brobot.updateSpeed(0, 0, 90 * DEGREE);
    TEST_ASSERT_TRUE(brobot.isBalancing());
    for (int i = 0; i < 20; i++)
        brobot.updateSpeed(0, 0, 90 * DEGREE);
    TEST_ASSERT_FALSE(brobot.isBalancing());
}

static void test_stop_reason()
{
    Brobot brobot(100);
    brobot.begin();
    waitForStart(brobot);
    TEST_ASSERT_EQUAL(0, brobot.getStopCount());
    brobot.updateSpeed(1, 0);
    brobot.updateSpeed(1, 0);
    TEST_ASSERT_EQUAL(1, brobot.getStopCount());
    TEST_ASSERT_EQUAL((int)Brobot::StopReason::Angle, (int)brobot.getStopReason());
    waitForStart(brobot);
    brobot.stop();
    TEST_ASSERT_EQUAL(2, brobot.getStopCount());
    TEST_ASSERT_EQUAL((int)Brobot::StopReason::Sensor, (int)brobot.getStopReason());
}

static void checkRateRatio(double scale, double samplesPerSecond, double delay, double frequency)
{
    fakeArduino() = FakeArduino();
    Brobot brobot(100);
    brobot.begin();
    // tilted by hand
    const double omega = 2 * PI * frequency;
    for (int i = 0; i < 600; i++)
    {
        double time = i / samplesPerSecond;
        fakeArduino().nowMicros = time * 1e6;
        brobot.updateSpeed(0.35 * sin(omega * (time - delay)), scale * 0.35 * omega * cos(omega * time));
    }
    TEST_ASSERT_FLOAT_WITHIN(fabs(scale) * 0.12, scale, brobot.getRateRatio());
    TEST_ASSERT_FLOAT_WITHIN(1.1 / samplesPerSecond, delay, brobot.getAngleDelay());
}

static void test_rate_ratio()
{
    for (double scale : {1.0, 0.4, 0.06, -1.0})
        for (double samplesPerSecond : {100.0, 41.0})
            for (double delay : {0.0, 0.04})
                for (double frequency : {1.0, 3.0})
                    checkRateRatio(scale, samplesPerSecond, delay, frequency);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_balances_after_tilt);
    RUN_TEST(test_survives_push);
    RUN_TEST(test_reaches_velocity_setpoint);
    RUN_TEST(test_velocity_is_limited);
    RUN_TEST(test_motors_stop_when_tilted_too_far);
    RUN_TEST(test_turning_uses_opposite_wheel_speeds);
    RUN_TEST(test_jitter_has_no_influence);
    RUN_TEST(test_restarts_from_standstill_after_fall);
    RUN_TEST(test_too_high_cutoff_is_limited);
    RUN_TEST(test_tolerates_dead_time);
    RUN_TEST(test_motors_stay_off_on_its_head);
    RUN_TEST(test_contradiction_stops_motors);
    RUN_TEST(test_stop_reason);
    RUN_TEST(test_rate_ratio);
    return UNITY_END();
}
