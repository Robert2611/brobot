#ifndef WEB_PROTOCOL_H
#define WEB_PROTOCOL_H

#include <string>
#include "DriveControl.h"

// Messages between the web page and the robot, all of them are text:
//   d <forward> <right>   drive, -1 to 1, sent every 100ms while the joystick is touched
//   s <id> <value>        change a setting
//   ?                     check of the connection, answered with !
// After connecting the page gets all settings as JSON.
class WebProtocol
{
public:
    void begin(Brobot *brobot, DriveControl *driveControl);
    // returns the answer, empty if there is none
    std::string handleMessage(const char *message);
    std::string settingsJson() const;

private:
    void changeSetting(const char *id, float value);

    Brobot *brobot = nullptr;
    DriveControl *driveControl = nullptr;
};
#endif
