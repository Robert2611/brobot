#ifndef BROBOT_H
#define BROBOT_H

#include "Recorder.h"
#include "PID.h"
#include "Butterworth.h"
#include "Motor.h"

/* default values, they can be changed in the ui */

// difference of both wheels in revolutions per second, each wheel gets the half
#define MAX_TURN_SPEED              3.0
// limit in revolutions per second^2, a jump would let the motors lose steps
#define TURN_ACCELERATION           6.0f
// longest delay between gyro and angle in seconds that is searched for
#define MAX_ANGLE_DELAY             0.08f
#define MAX_VELOCITY                2.0
#define MAX_VELOCITY_SETPOINT       (0.5 * MAX_VELOCITY)
#define MAX_ANGLE                   25
// acceleration for the test of the motors in revolutions per second^2
#define TEST_ACCELERATION           2.0f

// The DMP needs some time after power on to find the real orientation. The motors
// only start if the accelerometer confirms the angle for this time.
#define START_TILT_ERROR            20
#define START_TIME                  0.3f
// stop if they contradict each other while balancing, higher because of the acceleration
#define MAX_TILT_ERROR              60
#define MAX_TILT_ERROR_TIME         0.2f

// Low pass for the angle rate from the gyro, the angle itself is not filtered.
// Reduce this if the motors are noisy, but this also reduces the stability.
#define DEFAULT_CUTTOFF_FREQUENCY   45
// relative to the sampling rate
#define MAX_CUTTOFF_RATIO           0.45f

#define DEFAULT_VELOCITY_I_MAX      5
#define DEFAULT_VELOCITY_KP         12
#define DEFAULT_VELOCITY_KI         3

#define DEFAULT_ANGLE_KP            100
#define DEFAULT_ANGLE_KD            15


/* these settings should not be adjusted */

#define DEFAULT_ANGLE_SETPOINT      0
// should be 0, long term stability is done by the velocity controller
#define DEFAULT_ANGLE_KI            0
#define DEFAULT_ANGLE_I_MAX         0

#define DEFAULT_VELOCITY_SETPOINT   0
// best to leave this at 0 to not interfere with direct changes in velocity setpoint
#define DEFAULT_VELOCITY_KD         0

class Brobot{

    public:
    Brobot(float samplingRateHz);
    // Configures the pins of the motors. Not done by the constructor, since that runs
    // before the start of the framework, which uses pin 16 and 17 to search for PSRAM.
    void begin();
    void setCutOffFrequency(float cutoff);
    float getMaxCutOffFrequency() const { return MAX_CUTTOFF_RATIO * samplingRateHz; }
    void resetPID();
    // has to be called once for every new sample of the sensor
    // angle in rad, angleRate in rad/s with the same sign
    // tiltError: deviation between angle and accelerometer in rad
    void updateSpeed(float angle, float angleRate, float tiltError = 0);

    enum class StopReason { None, Angle, Contradiction, Sensor };
    // how often the motors were switched off while balancing and why
    int getStopCount() const { return stopCount; }
    StopReason getStopReason() const { return stopReason; }
    // number of processed samples
    uint32_t getSampleCount() const { return sampleCount; }
    // Rate of the gyro divided by the change of the angle, should be 1. Does not
    // depend on the number of samples and the delay of the angle.
    // Only updated while the robot is tilted back and forth, 0: not known yet
    float getRateRatio() const { return rateRatio; }
    // how much later than the gyro the angle arrives, in seconds
    float getAngleDelay() const { return angleDelay; }
    // Test of the motors: constant speed in revolutions per second without the
    // controller, for any angle. Zero switches back to the controller.
    void setTestSpeed(float speed) { testSpeed = speed; }
    void updateMotors(); 
    // stop the motors and restart the controller from standstill
    void stop(StopReason reason = StopReason::Sensor);

    void setTurnSpeed(float turnSpeed);
    // current velocity in motor revolutions per second
    float getVelocity() const { return v; }
    // driven distance in cm, average of both wheels
    float getDistance() const;
    // rotation in rad since the start, calculated from the steps, positive: right
    float getHeading() const;
    void setWheelDistance(float centimeter) { wheelDistance = centimeter; }
    // false if the robot has fallen or was stopped
    bool isBalancing() const { return balancing; }
    // last measured values in rad
    float getAngle() const { return lastAngle; }
    float getTiltError() const { return lastTiltError; }
    // time between two samples in seconds
    float getTimeStep() const { return 1 / samplingRateHz; }

    Recorder recorder;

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
    // requested cutoff frequency
    volatile float cutoff = 0;
    // cutoff frequency that is used by the filter
    float filterCutoff = 0;
    float turnSpeed = 0;
    volatile float wheelDistance;
    // follows turnSpeed with limited acceleration
    float currentTurnSpeed = 0;
    volatile bool balancing = false;
    volatile float testSpeed = 0;
    volatile int stopCount = 0;
    volatile StopReason stopReason = StopReason::None;
    volatile uint32_t sampleCount = 0;
    volatile float rateRatio = 0;
    volatile float angleDelay = 0;
    // the last rates of the gyro and their correlation with the change of the angle
    static const int RATE_HISTORY = 12;
    float rates[RATE_HISTORY] = {};
    float rateProducts[RATE_HISTORY] = {};
    float changeSquare = 0;
    float samplePeriod;
    uint32_t lastSampleMicros = 0;
    void updateRateRatio(float difference, float angleRate);
    void runTest(float dt);
    volatile float lastAngle = 0;
    volatile float lastTiltError = 0;
    // how long the angle is confirmed or contradicted by the accelerometer
    float confirmedTime = 0;
    float contradictedTime = 0;
    bool isAngleReliable(float dt, float tiltError);
    float v = 0;
    PID pidAngle;
    PID pidVelocity;
    Butterworth filter;
    Motor motor1;
    Motor motor2;
    float samplingRateHz;
};
#endif