#include <esp_now.h>
#include <WiFi.h>

// #define DEBUG

#define PIN_X 32
#define PIN_Y 33

#define ADC_RANGE 4096.0
#define OFFSET_X (-265)
#define OFFSET_Y (-143)
#define RANGE_X (ADC_HALF_RANGE - abs(OFFSET_X))
#define RANGE_Y (ADC_HALF_RANGE - abs(OFFSET_Y))

#define UPDATE_FREQUENCY 50

uint8_t brobotAddress[] = {0x24, 0x6f, 0x28, 0x10, 0x8a, 0xe0};

typedef struct remote_message
{
    float left_right;
    float forward_backward;
    bool button;
} remote_message;

remote_message message;

esp_now_peer_info_t peerInfo;

#ifdef DEBUG
void OnDataSent(const uint8_t *mac_addr, esp_now_send_status_t status)
{
    Serial.println(status == ESP_NOW_SEND_SUCCESS ? "Delivery Success" : "Delivery Fail");
}
#endif

void initESPNow()
{
    WiFi.mode(WIFI_STA);
    if (esp_now_init() != ESP_OK)
    {
#ifdef DEBUG
        Serial.println("Error initializing ESP-NOW");
#endif
        return;
    }

#ifdef DEBUG
    esp_now_register_send_cb(OnDataSent);
#endif

    // Register peer
    memcpy(peerInfo.peer_addr, brobotAddress, 6);
    peerInfo.channel = 0;
    peerInfo.encrypt = false;

    // Add peer
    if (esp_now_add_peer(&peerInfo) != ESP_OK)
    {
#ifdef DEBUG
        Serial.println("Failed to add peer");
#endif
        return;
    }
}

void setup()
{
#ifdef DEBUG
    Serial.begin(115200);
#endif
    initESPNow();
    pinMode(PIN_X, INPUT);
    pinMode(PIN_Y, INPUT);
}

float readJoystick(int pin, int offset)
{
    int total_range = ADC_RANGE;
    // we need to reduce the range to get from -1 to 1 even with an offset
    float range = total_range / 2 - abs(offset);
    float value = analogRead(pin);
    // shift half of the total range
    value -= total_range / 2;
    value -= offset;
    value /= range;
    return constrain(value, -1, 1);
}

void loop()
{
    static long last_update_ms = millis();
    if (millis() > last_update_ms + 1000 / UPDATE_FREQUENCY)
    {
        last_update_ms = millis();
        message.left_right = readJoystick(PIN_X, OFFSET_X);
        message.forward_backward = readJoystick(PIN_Y, OFFSET_Y);

#ifdef DEBUG
        Serial.print("l/r=");
        Serial.print(message.left_right);
        Serial.print("\tf/b=");
        Serial.println(message.forward_backward);
#endif

        esp_err_t result = esp_now_send(brobotAddress, (uint8_t *)&message, sizeof(message));
    }
}