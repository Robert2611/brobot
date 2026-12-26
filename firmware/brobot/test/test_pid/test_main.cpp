#include <unity.h>
#include "PID.h"

static const float DT = 0.01;
static PID pid;

void setUp() { pid = PID(); }
void tearDown() {}

static void test_proportional()
{
    pid.setpoint = 1;
    pid.kp = 10;
    updatePID(&pid, DT, 0.25);
    TEST_ASSERT_FLOAT_WITHIN(1e-5, 7.5, pid.out);
}

static void test_integral_accumulates()
{
    pid.setpoint = 1;
    pid.ki = 2;
    pid.i_max = 100;
    for (int i = 0; i < 100; i++)
        updatePID(&pid, DT, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 2, pid.out);
}

static void test_integral_is_limited_in_both_directions()
{
    pid.ki = 2;
    pid.i_max = 5;
    pid.setpoint = 100;
    for (int i = 0; i < 100; i++)
        updatePID(&pid, DT, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 5, pid.out);
    pid.setpoint = -100;
    for (int i = 0; i < 100; i++)
        updatePID(&pid, DT, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, -5, pid.out);
}

static void test_no_integral_with_ki_zero()
{
    pid.setpoint = 1;
    for (int i = 0; i < 100; i++)
        updatePID(&pid, DT, 0);
    TEST_ASSERT_EQUAL_FLOAT(0, pid.out);
}

static void test_derivative_counteracts_changes()
{
    pid.kd = 3;
    updatePID(&pid, DT, 0);
    updatePID(&pid, DT, 0.02);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, -6, pid.out);
}

static void test_measured_derivative()
{
    pid.kd = 3;
    pid.setpoint = 5;
    updatePID(&pid, DT, 0, 2);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, -6, pid.out);
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_proportional);
    RUN_TEST(test_integral_accumulates);
    RUN_TEST(test_integral_is_limited_in_both_directions);
    RUN_TEST(test_no_integral_with_ki_zero);
    RUN_TEST(test_derivative_counteracts_changes);
    RUN_TEST(test_measured_derivative);
    return UNITY_END();
}
