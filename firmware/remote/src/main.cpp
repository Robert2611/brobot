#include <esp_now.h>
#include <WiFi.h>

#define PIN_X       32
#define PIN_Y       33
#define PIN_BUTTON  25

#define OFFSET_X    (-245)
#define OFFSET_Y    (-245)

uint8_t brobotAddress[] = {0x24, 0x6f, 0x28, 0xb1, 0x9b, 0xb4};

typedef struct remote_message {
    float left_right;
    float forward_backward;
    bool button;
} remote_message;

remote_message message;

esp_now_peer_info_t peerInfo;


void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status) {
    Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Delivery Success" : "Delivery Fail");
}

void initESPNow(){
    WiFi.mode(WIFI_STA);
    if (esp_now_init() != ESP_OK)
    {
        Serial.println("Error initializing ESP-NOW");
        return;
    }
    esp_now_register_send_cb(OnDataSent);

    // Register peer
    memcpy(peerInfo.peer_addr, brobotAddress, 6);
    peerInfo.channel = 0;  
    peerInfo.encrypt = false;

    // Add peer
    if (esp_now_add_peer(&peerInfo) != ESP_OK)
    {
        Serial.println("Failed to add peer");
        return;
    }
}

void setup() {
    Serial.begin(115200);
    initESPNow();
    pinMode(PIN_X, INPUT);
    pinMode(PIN_Y, INPUT);
    pinMode(PIN_BUTTON, INPUT_PULLDOWN);
}

float readJoystick(int pin, int offset){
    int total_range = 4096;
    // we need to reduce the range to get from -1 to 1 even with an offset
    float range = total_range / 2 - abs(offset);
    float value = analogRead(pin);
    // shift half of the total range
    value -= total_range / 2;
    value -= offset;
    value /= range;
    if (value < -1)
        return -1;
    else if (value > 1)
        return 1;
    else
        return value;
}

void loop() {
    float range = 2048.0 - abs(OFFSET_Y);
    message.forward_backward = - readJoystick(PIN_Y, OFFSET_Y);
    message.left_right = readJoystick(PIN_X, OFFSET_X);
    message.button = digitalRead(PIN_BUTTON);

    esp_err_t result = esp_now_send(brobotAddress, (uint8_t *) &message, sizeof(message));

    delay(2000);
}