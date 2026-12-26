#ifndef DRIVE_CONTROL_H
#define DRIVE_CONTROL_H

#include <cmath>
#include "Brobot.h"
#include "DriveProgram.h"

// a source that does not send for this time is ignored
#define COMMAND_TIMEOUT_MILLIS 500

// ordered by priority, highest first
enum class DriveSource
{
    Remote,
    Phone,
    Count
};

// Decides which source drives the robot. The source with the highest priority
// that is deflected wins and cancels a running program. Without any command the robot balances on the spot.
class DriveControl
{
public:
    void begin(Brobot *brobot);
    // forward, right: -1 to 1, can be called from any task
    void command(DriveSource source, float forward, float right);
    // has to be called for each sample of the sensor, yaw in rad (positive: right)
    void update(float yaw);

    DriveProgram program;

private:
    struct Command
    {
        volatile float forward = 0;
        volatile float right = 0;
        volatile uint32_t receivedMillis = 0;
        // prevents that an old command gets valid again when millis() overflows
        volatile bool valid = false;
    };

    Brobot *brobot = nullptr;
    Command commands[(int)DriveSource::Count];
};
#endif
