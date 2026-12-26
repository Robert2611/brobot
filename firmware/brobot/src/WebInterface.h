#ifndef WEB_INTERFACE_H
#define WEB_INTERFACE_H

#include "WebProtocol.h"

// WiFi access point with the web page to control the robot, see web/index.html
class WebInterface
{
public:
    void begin(Brobot *brobot, DriveControl *driveControl);
};
#endif
