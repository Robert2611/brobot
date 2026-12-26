#ifndef REMOTE_H
#define REMOTE_H

#include <esp_now.h>
#include <string.h>
#include <HardwareSerial.h>
#include "Brobot.h"

// the remote sends every 100ms
#define REMOTE_TIMEOUT_MILLIS 500

typedef struct remote_message {
    float left_right;
    float forward_backward;
    bool button;
} remote_message;

class RemoteClass{
    public:
    void onMessageReceived(remote_message message);
    void begin(Brobot* brobot);
    // has to be called regularly, stops the robot if the connection is lost
    void update();

    private:
    Brobot *brobot;
    volatile uint32_t lastMessageMillis = 0;
    volatile bool connected = false;
};
extern RemoteClass Remote;

#endif