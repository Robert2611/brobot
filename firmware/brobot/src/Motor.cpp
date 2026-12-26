#include "Motor.h"
#include "Configuration.h"

byte Motor::microsteps;

void Motor::setMicrosteps(byte count)
{
    byte exponent = 0;
    if (count >= 32)
        exponent = 5;
    else if (count >= 16)
        exponent = 4;
    else if (count >= 8)
        exponent = 3;
    else if (count >= 4)
        exponent = 2;
    else if (count >= 2)
        exponent = 1;
    bool M0 = 1 & (exponent >> 0);
    bool M1 = 1 & (exponent >> 1);
    bool M2 = 1 & (exponent >> 2);
    digitalWrite(PIN_MICROSTEP_0, M0);
    digitalWrite(PIN_MICROSTEP_1, M1);
    digitalWrite(PIN_MICROSTEP_2, M2);
    //this will make sure to only set valid microsteps
    Motor::microsteps = 1 << exponent;
}

void Motor::begin()
{
    pinMode(pin_step, OUTPUT);
    pinMode(pin_dir, OUTPUT);
}

void Motor::setSpeed(float speed)
{
    currentSpeed = speed;
    if (!directionChanged)
    {
        bool dir_temp = (speed > 0);
        directionChanged = (direction != dir_temp);
        direction = dir_temp;
    }
    float freq = fabs(speed) * FULLSTEPS_PER_ROATION * Motor::microsteps;
    hold = freq < 0.01;
    if (!hold)
        stepPeriod = (unsigned long)1E6 / freq;
    //absolute maximum for DRV8825 is 4us between steps
    if (stepPeriod < 6)
        stepPeriod = 6;
}

void Motor::update()
{
    // the difference is also correct after an overflow of micros()
    if (!hold && ((uint32_t)micros() - lastStepMicros > stepPeriod))
    {
        lastStepMicros = micros();
        if (directionChanged)
        {
            directionChanged = false;
            digitalWrite(pin_dir, direction);
        }
        digitalWrite(pin_step, HIGH);
        //update the position
        position += direction ? 1 : -1;
        //1.9us is minimum according to datasheet of DRV8825
        delayMicroseconds(3);
        digitalWrite(pin_step, LOW);
    }
}

Motor::Motor(byte _pin_step, byte _pin_dir)
{
    pin_step = _pin_step;
    pin_dir = _pin_dir;
}

void Motor::initMotors()
{
    pinMode(PIN_MICROSTEP_0, OUTPUT);
    pinMode(PIN_MICROSTEP_1, OUTPUT);
    pinMode(PIN_MICROSTEP_2, OUTPUT);
    pinMode(PIN_ENABLE, OUTPUT);
    digitalWrite(PIN_ENABLE, LOW);
}