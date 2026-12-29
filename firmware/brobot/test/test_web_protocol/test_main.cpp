#include <unity.h>
#include "Pendulum.h"
#include "WebProtocol.h"

static Brobot *brobot;
static DriveControl *control;
static WebProtocol protocol;

void setUp()
{
    fakeArduino() = FakeArduino();
    brobot = new Brobot(100);
    brobot->begin();
    control = new DriveControl();
    control->begin(brobot);
    protocol.begin(brobot, control);
}

void tearDown()
{
    delete control;
    delete brobot;
}

static float driveWith(const char *message)
{
    Pendulum pendulum;
    for (int i = 0; i < 800; i++)
    {
        if (i % 10 == 0)
            protocol.handleMessage(message);
        control->update(0);
        pendulum.step(*brobot);
    }
    TEST_ASSERT_FALSE(pendulum.fallen);
    return brobot->getVelocity();
}

static void test_drive()
{
    TEST_ASSERT_FLOAT_WITHIN(0.05, 1, driveWith("d 1.000 0.000"));
    TEST_ASSERT_FLOAT_WITHIN(0.05, -1, driveWith("d -1.000 0.000"));
}

static void test_ping()
{
    brobot->updateSpeed(-0.1, 0, 0.5);
    // state of the program, angle, tilt error, motors, velocity, samples, stops, reason, rate ratio, delay, recorder
    TEST_ASSERT_EQUAL_STRING("!0 -5.7 28.6 0 0.00 1 0 0 0.00 0 0 0 0.00", protocol.handleMessage("?").c_str());
}

static void test_invalid_messages_are_ignored()
{
    const char *messages[] = {"", "d", "d 1", "d nan 0", "x 1 1", "s", "s a_kp", "s a_kp nan",
                              "s unknown 5", "s aVeryLongNameThatDoesNotFit 5"};
    std::string before = protocol.settingsJson();
    for (const char *message : messages)
        TEST_ASSERT_FLOAT_WITHIN(0.01, 0, driveWith(message));
    TEST_ASSERT_EQUAL_STRING(before.c_str(), protocol.settingsJson().c_str());
}

static void test_setting_is_applied_and_reported()
{
    // without gains only the angle setpoint in degree has an influence
    protocol.handleMessage("s a_kd 0");
    protocol.handleMessage("s a_set 2");
    waitForStart(*brobot, 2 * PI / 180);
    TEST_ASSERT_TRUE(brobot->isBalancing());
    brobot->updateSpeed(2 * PI / 180, 0);
    TEST_ASSERT_FLOAT_WITHIN(1e-4, 0, brobot->getVelocity());
    TEST_ASSERT_TRUE(protocol.settingsJson().find("\"id\":\"a_set\",\"label\":\"Winkel Sollwert [°]\",\"value\":2.00") != std::string::npos);
    protocol.handleMessage("s a_kd 15");
    protocol.handleMessage("s a_set 0");
}

static void test_setting_is_limited()
{
    protocol.handleMessage("s a_f 1000");
    TEST_ASSERT_TRUE(protocol.settingsJson().find("\"value\":45.00,\"min\":10.00,\"max\":45.00") != std::string::npos);
}

static void test_settings_are_complete()
{
    std::string json = protocol.settingsJson();
    TEST_ASSERT_EQUAL('[', json.front());
    TEST_ASSERT_EQUAL(']', json.back());
    int entries = 0;
    for (size_t i = 0; i < json.size(); i++)
        entries += json[i] == '{';
    for (size_t i = 0; i < json.size(); i++)
        entries -= json[i] == '}';
    TEST_ASSERT_EQUAL(0, entries);
}

static void test_motor_test_without_controller()
{
    // on its head, the controller would not start
    for (int i = 0; i < 200; i++)
    {
        if (i % 10 == 0)
            protocol.handleMessage("m 1");
        fakeArduino().nowMicros += 10000;
        control->update(0);
        brobot->updateSpeed(3, 0, 0);
    }
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 1, brobot->getVelocity());
    // stops without messages
    for (int i = 0; i < 100; i++)
    {
        fakeArduino().nowMicros += 10000;
        control->update(0);
        brobot->updateSpeed(3, 0, 0);
    }
    TEST_ASSERT_EQUAL_FLOAT(0, brobot->getVelocity());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_drive);
    RUN_TEST(test_ping);
    RUN_TEST(test_invalid_messages_are_ignored);
    RUN_TEST(test_setting_is_applied_and_reported);
    RUN_TEST(test_setting_is_limited);
    RUN_TEST(test_settings_are_complete);
    RUN_TEST(test_motor_test_without_controller);
    return UNITY_END();
}
