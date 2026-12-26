#include <unity.h>
#include "Arduino.h"
#include "Butterworth.h"

static const float SAMPLING_RATE = 100;

void setUp() {}
void tearDown() {}

// amplitude of the filtered signal for a sine with amplitude 1
static float gain(float cutoff, float frequency)
{
    Butterworth filter;
    filter.calculateCoefficients(cutoff / SAMPLING_RATE);
    float maximum = 0;
    for (int i = 0; i < 4000; i++)
    {
        float result = filter.filter(sin(2 * PI * frequency * i / SAMPLING_RATE));
        if (i > 2000)
            maximum = fmax(maximum, fabs(result));
    }
    return maximum;
}

static void test_constant_signal_is_not_changed()
{
    Butterworth filter;
    filter.calculateCoefficients(22 / SAMPLING_RATE);
    float result = 0;
    for (int i = 0; i < 100; i++)
        result = filter.filter(0.3);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.3, result);
}

static void test_low_frequency_passes()
{
    TEST_ASSERT_FLOAT_WITHIN(0.01, 1, gain(22, 1.03));
}

static void test_minus_3db_at_cutoff()
{
    TEST_ASSERT_FLOAT_WITHIN(0.02, 0.707, gain(22, 22.03));
    TEST_ASSERT_FLOAT_WITHIN(0.02, 0.707, gain(10, 10.03));
}

static void test_high_frequency_is_blocked()
{
    TEST_ASSERT_LESS_THAN_FLOAT(0.05, gain(10, 40.03));
}

static void test_no_jump_when_cutoff_changes()
{
    Butterworth filter;
    filter.calculateCoefficients(22 / SAMPLING_RATE);
    for (int i = 0; i < 100; i++)
        filter.filter(0.3);
    filter.calculateCoefficients(40 / SAMPLING_RATE);
    for (int i = 0; i < 10; i++)
        TEST_ASSERT_FLOAT_WITHIN(1e-4, 0.3, filter.filter(0.3));
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_constant_signal_is_not_changed);
    RUN_TEST(test_low_frequency_passes);
    RUN_TEST(test_minus_3db_at_cutoff);
    RUN_TEST(test_high_frequency_is_blocked);
    RUN_TEST(test_no_jump_when_cutoff_changes);
    return UNITY_END();
}
