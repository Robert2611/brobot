#ifndef DRIVE_PROGRAM_H
#define DRIVE_PROGRAM_H

#include <cmath>
#include "Arduino.h"

// limits in revolutions per second, one revolution is 22cm
#define PROGRAM_VELOCITY 0.5f
#define PROGRAM_TURN_SPEED 2.0f
#define PROGRAM_ACCELERATION 1.0f
// the program is canceled if the phone does not send anything for this time
#define PROGRAM_CONTACT_TIMEOUT_MILLIS 3000

#define PROGRAM_MAX_DISTANCE_CM 500.0f
#define PROGRAM_MAX_ANGLE_DEGREE 360.0f

struct DriveStep
{
    float distanceCm;
    // positive: right
    float turnDegree;
};

// Drives a sequence of straight lines and turns. All targets are relative to
// the start, so the errors of the single steps do not add up.
class DriveProgram
{
public:
    enum class State
    {
        Idle,
        Running,
        Done,
        Canceled,
        // robot is not balancing
        Fallen,
        // turned to the wrong side, see YAW_DIRECTION
        WrongDirection,
        Timeout,
        ConnectionLost
    };

    // can be called from any task, false if the values are not valid
    bool startLine(float distanceCm);
    bool startTurn(float degree);
    bool startSquare(float lengthCm);
    void cancel() { cancelRequested = true; }
    // has to be called regularly by the task that started the program
    void keepAlive() { lastContactMillis = millis(); }
    State getState() const { return startRequested ? State::Running : (State)state; }

    // called for each sample of the sensor: driven distance in cm, yaw in rad (positive: right)
    void update(float dt, float distanceCm, float yaw, bool balancing);
    // setpoints in revolutions per second
    float getVelocity() const { return velocity; }
    float getTurnSpeed() const { return turnSpeed; }

private:
    static const int MAX_STEPS = 8;

    bool start(const DriveStep *steps, int count);
    void finish(State newState);
    void beginStep();
    void approach(float dt, float distanceError, float yawError);
    bool isStepFinished(float dt, float distanceError, float yawError);

    DriveStep requestedSteps[MAX_STEPS];
    int requestedCount = 0;
    volatile bool startRequested = false;
    volatile bool cancelRequested = false;
    volatile uint32_t lastContactMillis = 0;

    volatile State state = State::Idle;
    DriveStep steps[MAX_STEPS];
    // keep the final position until the next command, otherwise the robot rolls
    // back when the integral of the velocity controller settles
    bool holding = false;
    int stepCount = 0;
    int step = 0;
    float stepTime = 0;
    float settledTime = 0;
    // time close to the target
    float nearTime = 0;
    // targets and continuous yaw relative to the start
    float targetDistance = 0;
    float targetYaw = 0;
    float startDistance = 0;
    float relativeYaw = 0;
    float lastYaw = 0;
    float velocity = 0;
    float turnSpeed = 0;
};
#endif
