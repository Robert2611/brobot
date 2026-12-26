#include <unity.h>
#include "Pendulum.h"
#include "UI.h"

void setUp()
{
    fakeArduino() = FakeArduino();
    fakeESPUI() = FakeESPUI();
}
void tearDown() {}

static void press(int button)
{
    Control *pad = ESPUI.find(ControlType::Pad, "Control");
    TEST_ASSERT_NOT_NULL(pad);
    pad->callback(pad, button);
}

static void test_forward_button_drives_until_released()
{
    Brobot brobot(100);
    Pendulum pendulum;
    UI ui;
    ui.begin(&brobot, &Serial);
    press(P_FOR_DOWN);
    pendulum.run(brobot, 8);
    TEST_ASSERT_FLOAT_WITHIN(0.05, 1, brobot.getVelocity());
    press(P_FOR_UP);
    pendulum.run(brobot, 8);
    TEST_ASSERT_FLOAT_WITHIN(0.05, 0, brobot.getVelocity());
}

static void test_velocity_slider()
{
    Brobot brobot(100);
    Pendulum pendulum;
    UI ui;
    ui.begin(&brobot, &Serial);
    Control *slider = ESPUI.find(ControlType::Slider, "Geschwindigkeit [%]");
    TEST_ASSERT_EQUAL(100, slider->value.toInt());
    slider->value = String(50);
    slider->callback(slider, 0);
    press(P_BACK_DOWN);
    pendulum.run(brobot, 8);
    TEST_ASSERT_FLOAT_WITHIN(0.05, -0.5 * MAX_VELOCITY_SETPOINT, brobot.getVelocity());
}

static void test_cutoff_slider_is_limited()
{
    Brobot brobot(100);
    UI ui;
    ui.begin(&brobot, &Serial);
    TEST_ASSERT_EQUAL(45, ESPUI.find(ControlType::Max, "A cutoff frequency")->value.toInt());
}

static void test_angle_setpoint_is_in_degree()
{
    Brobot brobot(100);
    UI ui;
    ui.begin(&brobot, &Serial);
    Control *slider = nullptr;
    for (Control &control : ESPUI.controls)
        if (control.type == ControlType::Slider && control.label.find("A set") == 0)
            slider = &control;
    TEST_ASSERT_NOT_NULL(slider);
    slider->value = String(2);
    slider->callback(slider, 0);
    // no acceleration at the setpoint, but in both directions around it
    brobot.setAngleKd(0);
    for (int i = 0; i < 50; i++)
        brobot.updateSpeed(2 * PI / 180);
    brobot.stop();
    brobot.updateSpeed(2 * PI / 180);
    TEST_ASSERT_FLOAT_WITHIN(1e-3, 0, brobot.getVelocity());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_forward_button_drives_until_released);
    RUN_TEST(test_velocity_slider);
    RUN_TEST(test_cutoff_slider_is_limited);
    RUN_TEST(test_angle_setpoint_is_in_degree);
    return UNITY_END();
}
