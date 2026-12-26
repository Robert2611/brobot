#ifndef PID_H
#define PID_H
#include "Arduino.h"

struct PID
{
    float last_value;
    float error_integral;
    float last_error;
    float setpoint;
    float error;
    float error_change;
    float out;

    float i_max;
    float kp;
    float ki;
    float kd;
};

// value_change: measured change of the value per second
inline void updatePID(struct PID *pid, float dt, float new_value, float value_change)
{
    pid->last_value = new_value;
    pid->last_error = pid->error;
    pid->error = pid->setpoint - new_value;
    pid->error_integral += pid->error * dt;
    if (fabs(pid->error_integral * pid->ki) > pid->i_max)
    {
        pid->error_integral = (pid->error_integral * pid->ki > 0) ? pid->i_max / pid->ki : -pid->i_max / pid->ki;
    }
    pid->error_change = -value_change;
    pid->out = pid->error * pid->kp + pid->error_integral * pid->ki + pid->error_change * pid->kd;
}

// the change is calculated from the last error
inline void updatePID(struct PID *pid, float dt, float new_value)
{
    float error = pid->setpoint - new_value;
    updatePID(pid, dt, new_value, (pid->error - error) / dt);
}
#endif
