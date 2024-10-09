#ifndef BROBOT_H
#define BROBOT_H

#include "PID.h"
#include "Butterworth.h"
#include "Motor.h"

#define MAX_TURN_SPEED 1.0
#define MAX_VELOCITY 2.0

// default values, they can be changed in the ui
#define DEFAULT_CUTTOFF_FREQUENCY   22

#define DEFAULT_ANGLE_SETPOINT      0
#define DEFAULT_ANGLE_I_MAX         5
#define DEFAULT_ANGLE_KP            14
#define DEFAULT_ANGLE_KI            0
#define DEFAULT_ANGLE_KD            11

#define DEFAULT_VELOCITY_SETPOINT   0
#define DEFAULT_VELOCITY_I_MAX      5
#define DEFAULT_VELOCITY_KP         14
#define DEFAULT_VELOCITY_KI         0
#define DEFAULT_VELOCITY_KD         11

class Brobot{

    public:
    Brobot(float samplingRateHz);
    void setCutOffFrequency(float cutoff);
    void resetPID();
    void updateSpeed(float angle);
    void updateMotors(); 

    void setTurnSpeed(float turnSpeed);

    // setters velocity 
    void setVelocitySetpoint(float value);
    void setVelocityImax(float value);
    void setVelocityKp(float value);
    void setVelocityKi(float value);
    void setVelocityKd(float value);

    // setters angle
    void setAngleSetpoint(float value);
    void setAngleImax(float value);
    void setAngleKp(float value);
    void setAngleKi(float value);
    void setAngleKd(float value);

    private:
    float cutoff;
    float turnSpeed = 0;
    float v;
    PID pidAngle;
    PID pidVelocity;
    Butterworth filter;
    Motor motor1;
    Motor motor2;
    float samplingRateHz;
    unsigned long pid_last_update_micros;
};
#endif