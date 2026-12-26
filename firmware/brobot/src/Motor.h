#ifndef MOTOR_H
#define MOTOR_H
#include "Arduino.h"

class Motor
{
public:
    Motor(byte pin_step, byte pin_dir);
    static void setMicrosteps(byte count);
    static void initMotors();
    void setSpeed(float speed);
    void update();
    void begin();
    static byte microsteps;
    // in microsteps, changed by the task that calls update
    volatile long position = 0;

private:
    float currentSpeed = 0;
    // requested direction
    bool direction = false;
    // direction that is currently set at the pin
    bool pinDirection = false;
    bool hold = true;
    uint32_t stepPeriod = 0;
    uint32_t lastStepMicros = 0;
    byte pin_step;
    byte pin_dir;
};
#endif