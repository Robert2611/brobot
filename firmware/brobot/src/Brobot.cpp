#include "Brobot.h"
#include <Configuration.h>

Brobot::Brobot(float samplingRateHz)
    : motor1(PIN_M1_STEP, PIN_M1_DIR)
    , motor2(PIN_M2_STEP, PIN_M2_DIR)
{
    this->samplingRateHz = samplingRateHz;
    resetPID();

    // motors
    Motor::initMotors();
    Motor::setMicrosteps(4);
    motor1.begin();
    motor2.begin();
}

void Brobot::setCutOffFrequency(float cutoff)
{
    // the filter is unstable from half of the sampling rate
    this->cutoff = constrain(cutoff, 1, MAX_CUTTOFF_RATIO * samplingRateHz);
}

void Brobot::resetPID()
{
    pidAngle = { 
        .setpoint = DEFAULT_ANGLE_SETPOINT,
        .i_max = DEFAULT_ANGLE_I_MAX,
        .kp = DEFAULT_ANGLE_KP,
        .ki = DEFAULT_ANGLE_KI,
        .kd = DEFAULT_ANGLE_KD,
    };
    pidVelocity = {
        .setpoint = DEFAULT_VELOCITY_SETPOINT,
        .i_max = DEFAULT_VELOCITY_I_MAX,
        .kp = DEFAULT_VELOCITY_KP,
        .ki = DEFAULT_VELOCITY_KI,
        .kd = DEFAULT_VELOCITY_KD,
    };
    setCutOffFrequency(DEFAULT_CUTTOFF_FREQUENCY);
}

void Brobot::updateSpeed(float angle, float rawAngleRate)
{
    // the sensor provides its data at a fixed rate, measuring the time here
    // would only add the jitter of the task
    const float dt = 1 / samplingRateHz;
    // the cutoff is changed by another task, only apply it between two samples
    float newCutoff = cutoff;
    if (newCutoff != filterCutoff)
    {
        filterCutoff = newCutoff;
        filter.calculateCoefficients(filterCutoff / samplingRateHz);
    }
    float angleRate = filter.filter(rawAngleRate);
    if (fabs(angle) > MAX_ANGLE * PI / 180)
    {
        stop();
    }
    else
    {
        balancing = true;
        updatePID(&pidAngle, dt, angle, angleRate);
        updatePID(&pidVelocity, dt, v);

        //accelerate
        double a = pidAngle.out - pidVelocity.out;
        v += a * dt;
        v = constrain(v, -MAX_VELOCITY, MAX_VELOCITY);
        motor1.setSpeed(v - turnSpeed / 2);
        motor2.setSpeed(v + turnSpeed / 2);

    #ifdef DEBUG
        // debug print
        Serial.print(angle);
        Serial.print(",");
        Serial.print(angleRate);
        Serial.print(",");
        Serial.print(v);
        Serial.print(",");
        Serial.println(a);
    #endif
    }
}

void Brobot::stop()
{
    balancing = false;
    v = 0;
    motor1.setSpeed(0);
    motor2.setSpeed(0);
    pidAngle.error_integral = 0;
    pidVelocity.error_integral = 0;
    pidVelocity.error = pidVelocity.setpoint;
}

float Brobot::getDistance() const
{
    float revolutions = (motor1.position + motor2.position) / 2.0 / (FULLSTEPS_PER_ROATION * Motor::microsteps);
    return revolutions * PI * WHEEL_DIAMETER_CM;
}

void Brobot::updateMotors()
{
    motor1.update();
    motor2.update();
}

void Brobot::setTurnSpeed(float turnSpeed)
{
    this->turnSpeed = turnSpeed;
}


// setters V
void Brobot::setVelocitySetpoint(float value)
{
    pidVelocity.setpoint = value;
}

void Brobot::setVelocityKp(float value)
{
    pidVelocity.kp = value;
}

void Brobot::setVelocityKi(float value)
{
    pidVelocity.ki = value;
}

void Brobot::setVelocityKd(float value)
{
    pidVelocity.kd = value;
}

void Brobot::setVelocityImax(float value)
{
    pidVelocity.i_max = value;
}



// setters A
void Brobot::setAngleSetpoint(float value)
{
    pidAngle.setpoint = value;
}

void Brobot::setAngleKp(float value)
{
    pidAngle.kp = value;
}

void Brobot::setAngleKi(float value)
{
    pidAngle.ki = value;
}

void Brobot::setAngleKd(float value)
{
    pidAngle.kd = value;
}

void Brobot::setAngleImax(float value)
{
    pidAngle.i_max = value;
}