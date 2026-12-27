#include "DriveProgram.h"
#include "Configuration.h"

static const float WHEEL_CIRCUMFERENCE_CM = PI * WHEEL_DIAMETER_CM;
// speed per remaining distance (1/s) and per remaining angle (revolutions/s per rad)
static const float DISTANCE_GAIN = 1.5;
static const float YAW_GAIN = 2;
// the step is finished if the target is reached exactly for a short time ...
static const float DISTANCE_TOLERANCE_CM = 0.7;
static const float YAW_TOLERANCE = 1.5 * PI / 180;
static const float SETTLE_TIME = 0.2;
// ... or if the robot was close to it for some time. It always sways a bit, so it
// might never stand still. The remaining error is corrected by the next step.
static const float NEAR_DISTANCE_CM = 4;
static const float NEAR_YAW = 5 * PI / 180;
static const float NEAR_TIME = 0.8;
// turned this far to the wrong side
static const float WRONG_DIRECTION_LIMIT = 30 * PI / 180;

bool DriveProgram::startLine(float distanceCm)
{
    if (!(fabs(distanceCm) <= PROGRAM_MAX_DISTANCE_CM))
        return false;
    const DriveStep line = {distanceCm, 0};
    return start(&line, 1);
}

bool DriveProgram::startTurn(float degree)
{
    if (!(fabs(degree) <= PROGRAM_MAX_ANGLE_DEGREE))
        return false;
    const DriveStep turn = {0, degree};
    return start(&turn, 1);
}

bool DriveProgram::startSquare(float lengthCm)
{
    if (!(lengthCm > 0 && lengthCm <= PROGRAM_MAX_DISTANCE_CM))
        return false;
    DriveStep square[8];
    for (int i = 0; i < 4; i++)
    {
        square[2 * i] = {lengthCm, 0};
        square[2 * i + 1] = {0, 90};
    }
    return start(square, 8);
}

bool DriveProgram::start(const DriveStep *newSteps, int count)
{
    // the last request was not processed yet
    if (startRequested)
        return false;
    for (int i = 0; i < count; i++)
        requestedSteps[i] = newSteps[i];
    requestedCount = count;
    keepAlive();
    cancelRequested = false;
    // must be the last one, update() runs in another task
    startRequested = true;
    return true;
}

void DriveProgram::finish(State newState)
{
    state = newState;
    holding = false;
    velocity = 0;
    turnSpeed = 0;
}

void DriveProgram::beginStep()
{
    targetDistance += steps[step].distanceCm;
    targetYaw += steps[step].turnDegree * PI / 180;
    stepTime = 0;
    settledTime = 0;
    nearTime = 0;
}

void DriveProgram::update(float dt, float distanceCm, float yaw, bool balancing)
{
    if (startRequested)
    {
        stepCount = requestedCount;
        for (int i = 0; i < stepCount; i++)
            steps[i] = requestedSteps[i];
        finish(State::Running);
        startRequested = false;
        startDistance = distanceCm;
        lastYaw = yaw;
        relativeYaw = targetYaw = targetDistance = 0;
        step = 0;
        beginStep();
    }
    // the yaw jumps between -180 and 180 degree
    relativeYaw += remainder(yaw - lastYaw, 2 * PI);
    lastYaw = yaw;

    float distanceError = targetDistance - (distanceCm - startDistance);
    if (holding)
    {
        // the heading is not held, the yaw of the sensor drifts
        if (cancelRequested || !balancing)
            finish(State::Done);
        else
            approach(dt, distanceError, 0);
        return;
    }
    if (state != State::Running)
        return;
    // read this first, it is written by another task
    uint32_t lastContact = lastContactMillis;
    if (cancelRequested)
        return finish(State::Canceled);
    if (!balancing)
        return finish(State::Fallen);
    if ((uint32_t)millis() - lastContact > PROGRAM_CONTACT_TIMEOUT_MILLIS)
        return finish(State::ConnectionLost);

    float yawError = targetYaw - relativeYaw;
    const DriveStep &current = steps[step];
    if (fabs(yawError) > fabs(current.turnDegree) * PI / 180 + WRONG_DIRECTION_LIMIT)
        return finish(State::WrongDirection);
    stepTime += dt;
    float expectedTime = fabs(current.distanceCm) / (PROGRAM_VELOCITY * WHEEL_CIRCUMFERENCE_CM)
                         + fabs(current.turnDegree) / 10;
    if (stepTime > 10 + 2 * expectedTime)
        return finish(State::Timeout);

    bool reached = fabs(distanceError) < DISTANCE_TOLERANCE_CM && fabs(yawError) < YAW_TOLERANCE;
    settledTime = reached ? settledTime + dt : 0;
    if (fabs(distanceError) < NEAR_DISTANCE_CM && fabs(yawError) < NEAR_YAW)
        nearTime += dt;
    if (settledTime > SETTLE_TIME || nearTime > NEAR_TIME)
    {
        step++;
        if (step == stepCount)
        {
            state = State::Done;
            holding = true;
            return;
        }
        beginStep();
        return;
    }

    approach(dt, distanceError, yawError);
}

void DriveProgram::approach(float dt, float distanceError, float yawError)
{
    float wantedVelocity = distanceError / WHEEL_CIRCUMFERENCE_CM * DISTANCE_GAIN;
    wantedVelocity = constrain(wantedVelocity, -PROGRAM_VELOCITY, PROGRAM_VELOCITY);
    float maxChange = PROGRAM_ACCELERATION * dt;
    velocity += constrain(wantedVelocity - velocity, -maxChange, maxChange);
    float wantedTurnSpeed = constrain(yawError * YAW_GAIN, -PROGRAM_TURN_SPEED, PROGRAM_TURN_SPEED);
    // the acceleration is limited by Brobot
    turnSpeed = wantedTurnSpeed;
}
