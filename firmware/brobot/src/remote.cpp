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


void RemoteClass::begin(Brobot *brobot)
{
    this->brobot = brobot;
    // Init ESP-NOW
    if (esp_now_init() != ESP_OK) {
        Serial.println("Error initializing ESP-NOW");
        return;
    }
    
    // Once ESPNow is successfully Init, we will register for recv CB to
    // get recv packer info
    esp_now_register_recv_cb(onDataReceived);
}

void RemoteClass::update()
{
    // read this first, a message can arrive at any time in another task
    uint32_t last = lastMessageMillis;
    if (connected && (uint32_t)millis() - last > REMOTE_TIMEOUT_MILLIS)
    {
        connected = false;
        brobot->setTurnSpeed(0);
        brobot->setVelocitySetpoint(0);
    }
}

void RemoteClass::onMessageReceived(remote_message message)
{
    lastMessageMillis = millis();
    connected = true;
    Serial.print("data received:");
    Serial.print(" f/b=");
    Serial.print(message.forward_backward);
    Serial.print(" l/r=");
    Serial.print(message.left_right);
    Serial.print(" b=");
    Serial.println(message.button);
    this->brobot->setTurnSpeed(constrain(message.left_right, -1, 1) * MAX_TURN_SPEED);
    this->brobot->setVelocitySetpoint(constrain(message.forward_backward, -1, 1) * MAX_VELOCITY_SETPOINT);
}