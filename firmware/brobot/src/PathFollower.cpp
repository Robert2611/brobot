#include "PathFollower.h"
#include "Arduino.h"
#include <cmath>

// the robot heads to a point that is this far in front of it
static const float LOOKAHEAD_CM = 4;
// used to calculate how tight a curve is
static const float CURVE_WINDOW_CM = 2.5;
// maximum rotation while driving in rad/s
static const float CURVE_RATE = 2.5;
static const float MIN_VELOCITY = 4;
// allowed velocity per distance to a slower part (1/s)
static const float BRAKE_GAIN = 1.5;

static float distanceBetween(PathPoint a, PathPoint b)
{
    return hypotf(b.forward - a.forward, b.right - a.right);
}

static float direction(PathPoint from, PathPoint to)
{
    return atan2f(to.right - from.right, to.forward - from.forward);
}

bool PathFollower::isValid(const PathPoint *points, int count)
{
    if (count < 2 || count > PATH_MAX_POINTS)
        return false;
    float length = 0, size = 0;
    for (int i = 0; i < count; i++)
    {
        // also false for nan
        if (!(fabs(points[i].forward) <= PATH_MAX_COORDINATE_CM && fabs(points[i].right) <= PATH_MAX_COORDINATE_CM))
            return false;
        if (i > 0)
            length += distanceBetween(points[i - 1], points[i]);
        size = fmax(size, distanceBetween(points[0], points[i]));
    }
    return size >= 1 && length <= PATH_MAX_LENGTH_CM;
}

void PathFollower::begin(const PathPoint *newPoints, int newCount, float maxVelocity)
{
    this->maxVelocity = maxVelocity;
    count = 0;
    for (int i = 0; i < newCount; i++)
    {
        PathPoint point = {newPoints[i].forward - newPoints[0].forward, newPoints[i].right - newPoints[0].right};
        float step = count > 0 ? distanceBetween(points[count - 1], point) : 0;
        // points at the same position have no direction
        if (count > 0 && step < 0.05f)
            continue;
        positions[count] = count > 0 ? positions[count - 1] + step : 0;
        points[count++] = point;
    }
    // change of the direction at each point
    limits[0] = limits[count - 1] = 0;
    for (int i = 1; i < count - 1; i++)
        limits[i] = fabs(remainderf(direction(points[i], points[i + 1]) - direction(points[i - 1], points[i]), 2 * PI));
    // slow in tight curves: from the end to the start, because the changes of the
    // previous points are still needed
    for (int i = count - 1; i >= 0; i--)
    {
        float change = 0;
        for (int k = i; k >= 0 && positions[i] - positions[k] <= 2 * CURVE_WINDOW_CM; k--)
            change += limits[k];
        float limit = change > 0 ? CURVE_RATE * 2 * CURVE_WINDOW_CM / change : maxVelocity;
        limits[i] = constrain(limit, MIN_VELOCITY, maxVelocity);
    }
    limits[count - 1] = 0;
    expectedTime = 0;
    for (int i = count - 2; i >= 0; i--)
    {
        float length = positions[i + 1] - positions[i];
        limits[i] = fmin(limits[i], limits[i + 1] + BRAKE_GAIN * length);
        expectedTime += length / fmax(limits[i], MIN_VELOCITY);
    }

    robot = {0, 0};
    lastDistance = 0;
    progress = 0;
    progressSegment = 0;
    update(0, 0);
}

// segment: start of the search, set to the found one. Continues straight behind the end.
PathPoint PathFollower::interpolate(float position, int &segment) const
{
    while (segment < count - 2 && position > positions[segment + 1])
        segment++;
    const PathPoint &a = points[segment], &b = points[segment + 1];
    float ratio = (position - positions[segment]) / (positions[segment + 1] - positions[segment]);
    return {a.forward + ratio * (b.forward - a.forward), a.right + ratio * (b.right - a.right)};
}

void PathFollower::update(float distance, float yaw)
{
    float driven = distance - lastDistance;
    lastDistance = distance;
    robot.forward += driven * cosf(yaw);
    robot.right += driven * sinf(yaw);

    // Continue at the closest point, but only search a bit ahead: the path can cross itself.
    int segment = progressSegment;
    float closest = distanceBetween(robot, interpolate(progress, segment));
    const float searchEnd = fmin(progress + 2 * LOOKAHEAD_CM, positions[count - 1]);
    for (int i = progressSegment; i < count - 1 && positions[i] < searchEnd; i++)
    {
        const PathPoint &a = points[i], &b = points[i + 1];
        float length = positions[i + 1] - positions[i];
        float along = ((robot.forward - a.forward) * (b.forward - a.forward)
                       + (robot.right - a.right) * (b.right - a.right)) / length;
        float position = constrain(positions[i] + along, fmax(positions[i], progress), fmin(positions[i + 1], searchEnd));
        int found = i;
        float current = distanceBetween(robot, interpolate(position, found));
        if (current < closest - 0.001f)
        {
            closest = current;
            progress = position;
            progressSegment = i;
        }
    }

    const PathPoint &last = points[count - 1], &previous = points[count - 2];
    remaining = positions[count - 1] - progress;
    float target = progress + LOOKAHEAD_CM;
    const float lastLength = positions[count - 1] - positions[count - 2];
    if (remaining < fmin(LOOKAHEAD_CM, lastLength))
    {
        // the robot can also be behind the end
        remaining = ((last.forward - robot.forward) * (last.forward - previous.forward)
                     + (last.right - robot.right) * (last.right - previous.right)) / lastLength;
        target = positions[count - 1] - remaining + LOOKAHEAD_CM;
    }
    segment = progressSegment;
    heading = direction(robot, interpolate(target, segment));

    const int next = progressSegment + 1;
    velocity = fmin(maxVelocity, limits[next] + BRAKE_GAIN * fmax(0, positions[next] - progress));
}
