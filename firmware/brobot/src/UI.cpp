#include "UI.h"


int UI::addSlider(const char *label, ControlColor color, float value, float min, float max, uint16_t parent, std::function<void (Control *, int)> callback)
{
    int sliderId = ESPUI.addControl(ControlType::Slider, label, String((int)value), color, parent, callback);
    ESPUI.addControl(ControlType::Min, label, String(min), ControlColor::None, sliderId);
    ESPUI.addControl(ControlType::Max, label, String(max), ControlColor::None, sliderId);
    return sliderId;
}

void UI::begin(Brobot* brobot)
{
    this->brobot = brobot;
    uint16_t controlTab = ESPUI.addControl(ControlType::Tab, "Steuern", "Steuern");
    ESPUI.addControl(ControlType::Pad, "Control", String(), COLOR_PETERRIVER, controlTab,
    [this](Control *c, int i) {
        //abs of the argument is always the button release
        switch (i)
        {
        //left and right
        case P_LEFT_UP:
        case P_RIGHT_UP:
            this->brobot->setTurnSpeed(0);
            break;
        case P_LEFT_DOWN:
            this->brobot->setTurnSpeed(-selectedTurnSpeed);
            break;
        case P_RIGHT_DOWN:
            this->brobot->setTurnSpeed(selectedTurnSpeed);
            break;
        //forward and backward
        case P_FOR_UP:
        case P_BACK_UP:
            this->brobot->setVelocitySetpoint(0);
            break;
        case P_FOR_DOWN:
            this->brobot->setVelocitySetpoint(selectedVelocity);
            break;
        case P_BACK_DOWN:
            this->brobot->setVelocitySetpoint(-selectedVelocity);
            break;
        }
    });

    addSlider("Geschwindigkeit [%]", COLOR_CARROT, selectedVelocity * 100 / MAX_VELOCITY, 0, 100, controlTab, [this](Control *c, int i) {
        selectedVelocity = c->value.toInt() * MAX_VELOCITY / 100;
    });
    addSlider("Rotationsgeschwindigkeit [%]", COLOR_CARROT, selectedTurnSpeed  * 100 / MAX_TURN_SPEED, 0, 100, controlTab, [this](Control *c, int i) {
        selectedTurnSpeed = c->value.toInt() * MAX_TURN_SPEED / 100;
    });
    
    uint16_t settingsTab = ESPUI.addControl(ControlType::Tab, "Einstellungen", "Einstellungen");

    addSlider("V kp", COLOR_CARROT, DEFAULT_VELOCITY_KP, 0, 100, settingsTab, [this](Control *c, int i) {
        this->brobot->setVelocityKp(c->value.toInt());
    });
    addSlider("V ki", COLOR_CARROT, DEFAULT_VELOCITY_KI, 0, 100, settingsTab, [this](Control *c, int i) {
        this->brobot->setVelocityKi(c->value.toInt());
    });
    addSlider("V kd", COLOR_CARROT, DEFAULT_VELOCITY_KD, 0, 100, settingsTab, [this](Control *c, int i) {
        this->brobot->setVelocityKd(c->value.toInt());
    });
    addSlider("V max integral", COLOR_CARROT, DEFAULT_VELOCITY_I_MAX, 0, 100, settingsTab, [this](Control *c, int i) {
        this->brobot->setVelocityImax(c->value.toInt());
    });

    addSlider("A cutoff frequency", COLOR_EMERALD, DEFAULT_CUTTOFF_FREQUENCY, 0, 100, settingsTab, [this](Control *c, int i) {
        this->brobot->setCutOffFrequency(c->value.toInt());
    });
    addSlider("A set", COLOR_EMERALD, DEFAULT_ANGLE_SETPOINT, 0, 100, settingsTab, [this](Control *c, int i) {
        this->brobot->setAngleSetpoint(c->value.toInt());
    });
    addSlider("A kp", COLOR_EMERALD, DEFAULT_ANGLE_KP, 0, 100, settingsTab, [this](Control *c, int i) {
        this->brobot->setAngleKp(c->value.toInt());
    });
    addSlider("A ki", COLOR_EMERALD, DEFAULT_ANGLE_KI, 0, 100, settingsTab, [this](Control *c, int i) {
        this->brobot->setAngleKi(c->value.toInt());
    });
    addSlider("A kd", COLOR_EMERALD, DEFAULT_ANGLE_KD, 0, 100, settingsTab, [this](Control *c, int i) {
        this->brobot->setAngleKd(c->value.toInt());
    });
    addSlider("A max integral", COLOR_EMERALD, DEFAULT_ANGLE_I_MAX, 0, 100, settingsTab, [this](Control *c, int i) {
        this->brobot->setAngleImax(c->value.toInt());
    });

    ESPUI.begin("BRobot");
}