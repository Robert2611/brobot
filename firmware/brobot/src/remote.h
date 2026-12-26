#ifndef REMOTE_H
#define REMOTE_H

#include <esp_now.h>
#include <string.h>
#include <HardwareSerial.h>
#include "DriveControl.h"

// deflections below are treated as released, the joystick is never exactly centered
#define REMOTE_DEADZONE 0.1f

typedef struct remote_message {
    float left_right;
    float forward_backward;
    bool button;
} remote_message;

class RemoteClass{
    public:
    void onMessageReceived(remote_message message);
    void begin(DriveControl* driveControl);

    private:
    DriveControl *driveControl;

};
extern RemoteClass Remote;

#endif
