#ifndef PATH_FOLLOWER_H
#define PATH_FOLLOWER_H

#define PATH_MAX_POINTS 250
#define PATH_MAX_LENGTH_CM 3000.0f
// coordinates have to be smaller than this
#define PATH_MAX_COORDINATE_CM 500.0f

struct PathPoint
{
    // in cm, seen from the robot at the start
    float forward;
    float right;
};

// Leads the robot along a line of points. The position is calculated from the
// driven distance and the yaw. The robot always heads to a point on the line
// a bit in front of it ("pure pursuit"), so errors of the position are corrected.
class PathFollower
{
public:
    // the first point is the position of the robot, false if the path is not valid
    static bool isValid(const PathPoint *points, int count);
    void begin(const PathPoint *points, int count, float maxVelocity);
    // distance in cm and yaw in rad (positive: right), both relative to the start
    void update(float distance, float yaw);

    // direction to drive in rad, relative to the start
    float getHeading() const { return heading; }
    // allowed velocity in cm/s, slower in front of tight curves and the end
    float getVelocity() const { return velocity; }
    // distance to the end in cm, negative if the robot is behind it
    float getRemaining() const { return remaining; }
    // 0 to 1
    float getProgress() const { return progress / positions[count - 1]; }
    // rough time for the whole path in s
    float getExpectedTime() const { return expectedTime; }

private:
    PathPoint interpolate(float position, int &segment) const;

    PathPoint points[PATH_MAX_POINTS];
    // distance of each point from the start along the path
    float positions[PATH_MAX_POINTS] = {1};
    // allowed velocity at each point
    float limits[PATH_MAX_POINTS];
    int count = 1;
    float maxVelocity = 0;
    float expectedTime = 0;

    PathPoint robot;
    float lastDistance = 0;
    // reached part of the path
    float progress = 0;
    int progressSegment = 0;
    float heading = 0;
    float velocity = 0;
    float remaining = 0;
};
#endif
