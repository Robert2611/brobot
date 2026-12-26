#include "remote.h"


RemoteClass Remote;

void onDataReceived(const uint8_t * mac_addr, const uint8_t *data, int data_len)
{
    if (data_len != sizeof(remote_message))
        return;
    remote_message message;
    memcpy(&message, data, sizeof(message));
    Remote.onMessageReceived(message);
}


void RemoteClass::begin(DriveControl *driveControl)
{
    this->driveControl = driveControl;
    // Init ESP-NOW
    if (esp_now_init() != ESP_OK) {
        Serial.println("Error initializing ESP-NOW");
        return;
    }
    
    // Once ESPNow is successfully Init, we will register for recv CB to
    // get recv packer info
    esp_now_register_recv_cb(onDataReceived);
}

static float applyDeadzone(float value)
{
    float amount = (fabs(value) - REMOTE_DEADZONE) / (1 - REMOTE_DEADZONE);
    if (amount < 0)
        return 0;
    return value < 0 ? -amount : amount;
}

void RemoteClass::onMessageReceived(remote_message message)
{
    Serial.print("data received:");
    Serial.print(" f/b=");
    Serial.print(message.forward_backward);
    Serial.print(" l/r=");
    Serial.print(message.left_right);
    Serial.print(" b=");
    Serial.println(message.button);
    driveControl->command(DriveSource::Remote, applyDeadzone(message.forward_backward), applyDeadzone(message.left_right));
}
