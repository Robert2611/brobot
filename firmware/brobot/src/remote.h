#ifndef REMOTE_H
#define REMOTE_H

#include <esp_now.h>
#include <string.h>
#include <HardwareSerial.h>
#include "Brobot.h"

typedef struct remote_message {
    float left_right;
    float forward_backward;
    bool button;
} remote_message;

class RemoteClass{
    public:
    void onMessageReceived(remote_message message);
    void begin(Brobot* brobot);

    private:
    Brobot *brobot;

};
extern RemoteClass Remote;

#endif