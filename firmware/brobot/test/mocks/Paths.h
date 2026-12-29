// Paths for tests and simulation, sent like the web page does it.
#ifndef PATHS_H
#define PATHS_H

#include "WebProtocol.h"
#include <map>
#include <string>
#include <vector>

typedef std::vector<PathPoint> Path;

inline std::map<std::string, Path> examplePaths()
{
    std::map<std::string, Path> paths;
    for (int i = 0; i <= 120; i++)
    {
        double t = 2 * PI * i / 120;
        paths["circle"].push_back({(float)(25 * sin(t)), (float)(25 - 25 * cos(t))});
        paths["small circle"].push_back({(float)(8 * sin(t)), (float)(8 - 8 * cos(t))});
        // starts diagonally in the center
        paths["eight"].push_back({(float)(20 * sin(2 * t)), (float)(35 * sin(t))});
        paths["wave"].push_back({(float)(i * 1.2), (float)(12 * sin(2 * t))});
        // away from the user, the robot has to turn around first
        paths["backward"].push_back({(float)(-i * 0.5), 0});
    }
    paths["corners"] = {{0, 0}, {40, 0}, {40, 40}, {0, 40}, {30, 10}};
    paths["back and forth"] = {{0, 0}, {40, 0}, {5, 0}, {40, 5}};
    return paths;
}

// returns the last answer
inline std::string sendPath(WebProtocol &protocol, const Path &path)
{
    const size_t pointsPerMessage = 15;
    for (size_t i = 0; i < path.size(); i += pointsPerMessage)
    {
        std::string message = "w " + std::to_string(i);
        for (size_t k = i; k < path.size() && k < i + pointsPerMessage; k++)
        {
            char point[40];
            snprintf(point, sizeof(point), " %.1f %.1f", path[k].forward, path[k].right);
            message += point;
        }
        protocol.handleMessage(message.c_str());
    }
    return protocol.handleMessage(("p path " + std::to_string(path.size())).c_str());
}

// distance of a point to a path
inline double distanceToPath(const Path &path, double forward, double right)
{
    double result = 1e9;
    for (size_t i = 0; i + 1 < path.size(); i++)
    {
        double x = path[i + 1].forward - path[i].forward, y = path[i + 1].right - path[i].right;
        double length = x * x + y * y;
        double ratio = length > 0 ? ((forward - path[i].forward) * x + (right - path[i].right) * y) / length : 0;
        ratio = fmin(1, fmax(0, ratio));
        result = fmin(result, hypot(path[i].forward + ratio * x - forward, path[i].right + ratio * y - right));
    }
    return result;
}

// largest distance between two paths in both directions, so that also missing parts are noticed
inline double difference(const Path &a, const Path &b)
{
    double result = 0;
    for (const PathPoint &point : a)
        result = fmax(result, distanceToPath(b, point.forward, point.right));
    for (const PathPoint &point : b)
        result = fmax(result, distanceToPath(a, point.forward, point.right));
    return result;
}
#endif
