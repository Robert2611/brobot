#ifndef WEB_PROTOCOL_H
#define WEB_PROTOCOL_H

#include <string>
#include "DriveControl.h"

// Messages between the web page and the robot, all of them are text:
//   d <forward> <right>   drive, -1 to 1, sent every 100ms while the joystick is touched
//   s <id> <value>        change a setting
//   p line <cm>           programs, answered like ?
//   p turn <degree>       positive: right
//   p square <cm>         length of one side
//   p triangle <cm>       length of one side
//   p return <cm>         drive, turn around and come back
//   p dance
//   p stop
//   ?                     sent every second, answered with
//                         !<DriveProgram::State> <angle> <tilt error> <motors on> <velocity>
//                         <sample count> <stop count> <Brobot::StopReason> <rate ratio>
//                         <delay of the angle in ms> <Recorder::State> <recorded samples>,
//                         angles in degree
//   r                     start a recording, the page loads it from /recording.csv
//   m <speed>             test of the motors without controller, repeated like d
// After connecting the page gets all settings as JSON.
class WebProtocol
{
public:
    void begin(Brobot *brobot, DriveControl *driveControl);
    // returns the answer, empty if there is none
    std::string handleMessage(const char *message);
    std::string settingsJson() const;

private:
    std::string status() const;
    std::string describeSettings() const;
    void changeSetting(const char *id, float value);

    Brobot *brobot = nullptr;
    DriveControl *driveControl = nullptr;
};
#endif
