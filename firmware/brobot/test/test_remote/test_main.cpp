#include <unity.h>
#include <vector>
#include "Pendulum.h"
#include "remote.h"

void setUp() { fakeArduino() = FakeArduino(); }
void tearDown() {}

static void send(float leftRight, float forwardBackward)
{
    remote_message message = {leftRight, forwardBackward, false};
    fakeEspNowCallback()(nullptr, (const uint8_t *)&message, sizeof(message));
}

// run the robot while the remote sends every 100ms
static void drive(Brobot &brobot, Pendulum &pendulum, float forwardBackward, float seconds)
{
    for (int i = 0; i < seconds * 10; i++)
    {
        send(0, forwardBackward);
        for (int j = 0; j < 10; j++)
        {
            Remote.update();
            pendulum.step(brobot);
        }
    }
}

static void test_forward_backward_sets_velocity()
{
    Brobot brobot(100);
    Pendulum pendulum;
    Remote.begin(&brobot);
    drive(brobot, pendulum, 0.5, 8);
    TEST_ASSERT_FLOAT_WITHIN(0.05, 0.5 * MAX_VELOCITY_SETPOINT, brobot.getVelocity());
}

static void test_values_are_limited()
{
    Brobot brobot(100);
    Pendulum pendulum;
    Remote.begin(&brobot);
    drive(brobot, pendulum, -7, 8);
    TEST_ASSERT_FLOAT_WITHIN(0.05, -MAX_VELOCITY_SETPOINT, brobot.getVelocity());
}

static void test_message_with_wrong_length_is_ignored()
{
    Brobot brobot(100);
    Pendulum pendulum;
    Remote.begin(&brobot);
    send(0, 0.5);
    std::vector<uint8_t> data(3, 0);
    fakeEspNowCallback()(nullptr, data.data(), data.size());
    pendulum.run(brobot, 8);
    TEST_ASSERT_FLOAT_WITHIN(0.05, 0.5 * MAX_VELOCITY_SETPOINT, brobot.getVelocity());
}

static void test_stops_when_connection_is_lost()
{
    Brobot brobot(100);
    Pendulum pendulum;
    Remote.begin(&brobot);
    drive(brobot, pendulum, 1, 8);
    for (int i = 0; i < 800; i++)
    {
        Remote.update();
        pendulum.step(brobot);
    }
    TEST_ASSERT_FALSE(pendulum.fallen);
    TEST_ASSERT_FLOAT_WITHIN(0.05, 0, brobot.getVelocity());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_forward_backward_sets_velocity);
    RUN_TEST(test_values_are_limited);
    RUN_TEST(test_message_with_wrong_length_is_ignored);
    RUN_TEST(test_stops_when_connection_is_lost);
    return UNITY_END();
}
