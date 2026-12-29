#include "DriveProgram.h"
#include "Configuration.h"
#include "Brobot.h"

static const float WHEEL_CIRCUMFERENCE_CM = PI * WHEEL_DIAMETER_CM;
// rotation of the robot in rad if the difference of the wheels is one revolution
static const float YAW_PER_REVOLUTION = WHEEL_CIRCUMFERENCE_CM / WHEEL_DISTANCE_CM;
// some reserve to the acceleration of Brobot
static const float YAW_ACCELERATION = 0.7f * TURN_ACCELERATION * YAW_PER_REVOLUTION;
// speed per remaining distance and per remaining angle (1/s)
static const float DISTANCE_GAIN = 1.5;
static const float YAW_GAIN = 8;
// turns on the spot if the direction of the path differs more than this
static const float PATH_MAX_YAW_ERROR = 60 * PI / 180;
// errors that are small enough to start the next step
static const float PASS_DISTANCE_CM = 1.5;
static const float PASS_YAW = 3 * PI / 180;
// the last step is finished if the target is reached exactly for a short time ...
static const float DISTANCE_TOLERANCE_CM = 0.7;
static const float YAW_TOLERANCE = 1.5 * PI / 180;
static const float SETTLE_TIME = 0.2;
// ... or if the robot was close to it for some time. It always sways a bit, so it
// might never stand still.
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

bool DriveProgram::startTriangle(float lengthCm)
{
    if (!(lengthCm > 0 && lengthCm <= PROGRAM_MAX_DISTANCE_CM))
        return false;
    const DriveStep triangle[] = {{lengthCm, 0}, {0, 120}, {lengthCm, 0}, {0, 120}, {lengthCm, 0}, {0, 120}};
    return start(triangle, 6);
}

bool DriveProgram::startReturn(float lengthCm)
{
    if (!(lengthCm > 0 && lengthCm <= PROGRAM_MAX_DISTANCE_CM))
        return false;
    const DriveStep steps[] = {{lengthCm, 0}, {0, 180}, {lengthCm, 0}, {0, 180}};
    return start(steps, 4);
}

bool DriveProgram::startDance()
{
    const float angle = 35;
    const DriveStep dance[] = {{0, angle}, {0, -2 * angle}, {0, 2 * angle}, {0, -2 * angle},
                               {0, 2 * angle}, {0, -2 * angle}, {0, 2 * angle}, {0, -angle}};
    return start(dance, 8);
}

bool DriveProgram::start(const DriveStep *newSteps, int count)
{
    // the last request was not processed yet
    if (startRequested)
        return false;
    for (int i = 0; i < count; i++)
        requestedSteps[i] = newSteps[i];
    requestedCount = count;
    pathRequested = false;
    return request();
}

int DriveProgram::addPathPoints(int index, const PathPoint *points, int count)
{
    // the last request was not processed yet
    if (startRequested)
        return 0;
    if (index == 0)
        requestedPathCount = 0;
    if (index == requestedPathCount && index + count <= PATH_MAX_POINTS)
        for (int i = 0; i < count; i++)
            requestedPath[requestedPathCount++] = points[i];
    return requestedPathCount;
}

bool DriveProgram::startPath(int count)
{
    if (startRequested || count != requestedPathCount || !PathFollower::isValid(requestedPath, count))
        return false;
    pathRequested = true;
    return request();
}

bool DriveProgram::request()
{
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
        startDistance = distanceCm;
        lastYaw = yaw;
        relativeYaw = targetYaw = targetDistance = 0;
        step = 0;
        followsPath = pathRequested;
        pathProgress = 0;
        if (followsPath)
        {
            path.begin(requestedPath, requestedPathCount, PROGRAM_VELOCITY * WHEEL_CIRCUMFERENCE_CM);
            stepTime = settledTime = nearTime = 0;
        }
        else
            beginStep();
        // must be the last one, the next request overwrites the values
        startRequested = false;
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
    if (followsPath)
        return followPath(dt, distanceCm - startDistance);

    float yawError = targetYaw - relativeYaw;
    const DriveStep &current = steps[step];
    if (fabs(yawError) > fabs(current.turnDegree) * PI / 180 + WRONG_DIRECTION_LIMIT)
        return finish(State::WrongDirection);
    stepTime += dt;
    float expectedTime = fabs(current.distanceCm) / (PROGRAM_VELOCITY * WHEEL_CIRCUMFERENCE_CM)
                         + fabs(current.turnDegree) / 10;
    if (stepTime > 10 + 2 * expectedTime)
        return finish(State::Timeout);

    if (isStepFinished(dt, distanceError, yawError))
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

void DriveProgram::followPath(float dt, float distance)
{
    path.update(distance, relativeYaw);
    pathProgress = path.getProgress();
    stepTime += dt;
    if (stepTime > 15 + 3 * path.getExpectedTime())
        return finish(State::Timeout);

    float remaining = path.getRemaining();
    float yawError = remainder(path.getHeading() - relativeYaw, 2 * PI);
    if (isEndReached(dt, fabs(remaining), 0))
    {
        pathProgress = 1;
        state = State::Done;
        // hold the end of the path
        targetDistance = distance + remaining;
        holding = true;
        return;
    }
    float wantedVelocity = path.getVelocity();
    if (remaining < NEAR_DISTANCE_CM)
        wantedVelocity = remaining * DISTANCE_GAIN;
    float limit = cosf(PATH_MAX_YAW_ERROR);
    wantedVelocity *= constrain((cosf(yawError) - limit) / (1 - limit), 0, 1);
    setSpeeds(dt, wantedVelocity / WHEEL_CIRCUMFERENCE_CM, yawError);
}

bool DriveProgram::isStepFinished(float dt, float distanceError, float yawError)
{
    distanceError = fabs(distanceError);
    yawError = fabs(yawError);
    // Continue without a stop, the next step corrects the remaining error
    if (step + 1 < stepCount)
        return distanceError < (steps[step].distanceCm != 0 ? PASS_DISTANCE_CM : NEAR_DISTANCE_CM)
               && yawError < PASS_YAW;

    return isEndReached(dt, distanceError, yawError);
}

bool DriveProgram::isEndReached(float dt, float distanceError, float yawError)
{
    bool reached = distanceError < DISTANCE_TOLERANCE_CM && yawError < YAW_TOLERANCE;
    settledTime = reached ? settledTime + dt : 0;
    if (distanceError < NEAR_DISTANCE_CM && yawError < NEAR_YAW)
        nearTime += dt;
    return settledTime > SETTLE_TIME || nearTime > NEAR_TIME;
}

// wanted rate in rad/s for the remaining angle: proportional close to the target,
// further away as fast as possible to still be able to stop in time
static float getYawRate(float yawError)
{
    const float linear = YAW_ACCELERATION / (YAW_GAIN * YAW_GAIN);
    float error = fabs(yawError);
    float rate = error < linear ? error * YAW_GAIN : sqrt(2 * YAW_ACCELERATION * (error - linear / 2));
    return yawError > 0 ? rate : -rate;
}

void DriveProgram::approach(float dt, float distanceError, float yawError)
{
    setSpeeds(dt, distanceError / WHEEL_CIRCUMFERENCE_CM * DISTANCE_GAIN, yawError);
}

void DriveProgram::setSpeeds(float dt, float wantedVelocity, float yawError)
{
    wantedVelocity = constrain(wantedVelocity, -PROGRAM_VELOCITY, PROGRAM_VELOCITY);
    float maxChange = PROGRAM_ACCELERATION * dt;
    velocity += constrain(wantedVelocity - velocity, -maxChange, maxChange);
    turnSpeed = constrain(getYawRate(yawError) / YAW_PER_REVOLUTION, -PROGRAM_TURN_SPEED, PROGRAM_TURN_SPEED);
}
