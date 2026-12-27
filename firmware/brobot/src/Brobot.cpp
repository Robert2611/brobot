#include "Brobot.h"
#include <Configuration.h>

Brobot::Brobot(float samplingRateHz)
    : motor1(PIN_M1_STEP, PIN_M1_DIR)
    , motor2(PIN_M2_STEP, PIN_M2_DIR)
{
    this->samplingRateHz = samplingRateHz;
    samplePeriod = 1 / samplingRateHz;
    wheelDistance = WHEEL_DISTANCE_CM;
    resetPID();
}

void Brobot::begin()
{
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

void Brobot::updateSpeed(float angle, float rawAngleRate, float tiltError)
{
    updateRateRatio(angle - lastAngle, rawAngleRate);
    lastAngle = angle;
    lastTiltError = tiltError;
    sampleCount = sampleCount + 1;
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
    if (testSpeed != 0)
    {
        runTest(dt);
        return;
    }
    bool upright = fabs(angle) <= MAX_ANGLE * PI / 180;
    if (!upright)
        confirmedTime = 0;
    if (!upright || !isAngleReliable(dt, tiltError))
    {
        stop(upright ? StopReason::Contradiction : StopReason::Angle);
    }
    else
    {
        balancing = true;
        updatePID(&pidAngle, dt, angle, angleRate);
        updatePID(&pidVelocity, dt, v);

        //accelerate
        float excitation = recorder.getExcitation();
        double a = pidAngle.out - pidVelocity.out + excitation;
        v += a * dt;
        v = constrain(v, -MAX_VELOCITY, MAX_VELOCITY);
        recorder.add(angle, rawAngleRate, pidVelocity.setpoint, v, excitation);
        const float maxChange = TURN_ACCELERATION * dt;
        currentTurnSpeed += constrain(turnSpeed - currentTurnSpeed, -maxChange, maxChange);
        motor1.setSpeed(v - currentTurnSpeed / 2);
        motor2.setSpeed(v + currentTurnSpeed / 2);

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

bool Brobot::isAngleReliable(float dt, float tiltError)
{
    if (balancing)
    {
        contradictedTime = tiltError > MAX_TILT_ERROR * PI / 180 ? contradictedTime + dt : 0;
        if (contradictedTime < MAX_TILT_ERROR_TIME)
            return true;
        confirmedTime = 0;
        return false;
    }
    confirmedTime = tiltError < START_TILT_ERROR * PI / 180 ? confirmedTime + dt : 0;
    if (confirmedTime < START_TIME)
        return false;
    confirmedTime = 0;
    return true;
}

void Brobot::updateRateRatio(float difference, float angleRate)
{
    // measured, because samples can get lost
    uint32_t now = micros();
    float period = (uint32_t)(now - lastSampleMicros) * 1e-6f;
    lastSampleMicros = now;
    if (period > 0.001f && period < 0.1f)
        samplePeriod += 0.02f * (period - samplePeriod);

    for (int i = RATE_HISTORY - 1; i > 0; i--)
        rates[i] = rates[i - 1];
    rates[0] = angleRate;
    // jump from 180 to -180 degree or first sample
    if (fabs(difference) > 0.5f)
        return;
    // regression over about the last second for each possible delay
    float change = difference / samplePeriod;
    changeSquare = 0.99f * changeSquare + change * change;
    int best = 0;
    for (int i = 0; i < RATE_HISTORY; i++)
    {
        rateProducts[i] = 0.99f * rateProducts[i] + change * rates[i];
        // half a period of the movement would look like a wrong sign
        bool possible = i * samplePeriod < MAX_ANGLE_DELAY;
        if (possible && fabs(rateProducts[i]) > fabs(rateProducts[best]))
            best = i;
    }
    // at least about 20 degree per second
    if (changeSquare > 10)
    {
        rateRatio = rateProducts[best] / changeSquare;
        angleDelay = best * samplePeriod;
    }
}

void Brobot::runTest(float dt)
{
    balancing = false;
    recorder.abort();
    confirmedTime = 0;
    float maxChange = TEST_ACCELERATION * dt;
    v += constrain(testSpeed - v, -maxChange, maxChange);
    motor1.setSpeed(v);
    motor2.setSpeed(v);
}

void Brobot::stop(StopReason reason)
{
    if (balancing)
    {
        stopCount = stopCount + 1;
        stopReason = reason;
    }
    currentTurnSpeed = 0;
    recorder.abort();
    balancing = false;
    contradictedTime = 0;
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

float Brobot::getHeading() const
{
    const float centimeterPerStep = PI * WHEEL_DIAMETER_CM / (FULLSTEPS_PER_ROATION * Motor::microsteps);
    return (motor2.position - motor1.position) * centimeterPerStep / wheelDistance;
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