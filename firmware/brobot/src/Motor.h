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
    long position;

private:
    float currentSpeed;
    bool directionChanged;
    bool direction;
    bool hold;
    unsigned long stepPeriod;
    unsigned long lastStepMicros;
    byte pin_step;
    byte pin_dir;
};
#endif