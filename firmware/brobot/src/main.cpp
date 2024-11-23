
// toggle to switch between remote control and wifi
#define USE_REMOTE_CONTROL
//#define DEBUG 

#include <stdint.h>
#include "Configuration.h"
#include "soc/timer_group_struct.h"
#include "soc/timer_group_reg.h"
#include <WiFi.h>
#include <DNSServer.h>
#include "DMP.h"
#include <Brobot.h>
#include "FS.h"
#include <esp_wifi.h>
#ifdef USE_REMOTE_CONTROL
    #include "remote.h"
#else
    #include "UI.h"
#endif
#include "ESP32Encoder.h"


DMP dmp;
Brobot brobot(DMP_SAMPLING_RATE_HZ);

ESP32Encoder encoder1;
ESP32Encoder encoder2;

#ifndef USE_REMOTE_CONTROL
    #define WIFI_SSID       "FRITZ!Box 6890 KD"
    #define WIFI_PASSWORD   "<ENTER CORRECT PASSWORD HERE>"
    UI ui;
#endif

TaskHandle_t motorTask;
TaskHandle_t communicationTask;
TaskHandle_t mpuTask;

int blinkCounter = 0;

// Interrupt: only set the flag, that new data is available
IRAM_ATTR void dmpDataReady()
{
    dmp.setDataReady();
}

void printMacAddress()
{
    uint8_t baseMac[6];
    esp_err_t ret = esp_wifi_get_mac(WIFI_IF_STA, baseMac);
    if (ret == ESP_OK)
    {
        Serial.printf(
            "MAC Address: %02x:%02x:%02x:%02x:%02x:%02x\n",
            baseMac[0], baseMac[1], baseMac[2],
            baseMac[3], baseMac[4], baseMac[5]
        );
    }
    else
    {
        Serial.println("Failed to read MAC address");
    }
}



void DoMPU(void *parameters)
{
    delay(1000);
    for (;;)
    {
        //Main loop to read data from the dmp and calculate speed

        // wait for MPU interrupt or extra packet(s) available
        while (!dmp.hasNewData())
            delay(1);
        dmp.update();
        //run the PID
        brobot.updateSpeed(dmp.getAngle());
        
        Serial.println(String(dmp.getAngle()) + String((int32_t)encoder1.getCount()) + ";" +String((int32_t)encoder2.getCount()));
        //update the LED
        digitalWrite(PIN_LED, blinkCounter < 50 ? LOW : HIGH);
        if (blinkCounter == 100)
            blinkCounter = 0;
        else
            blinkCounter++;
    }
}

void unblock()
{
    //do not block, solution from https://github.com/espressif/arduino-esp32/issues/922
    TIMERG0.wdt_wprotect = TIMG_WDT_WKEY_VALUE;
    TIMERG0.wdt_feed = 1;
    TIMERG0.wdt_wprotect = 0;
}

void DoMotorTask(void *parameters)
{
    for (;;)
    {
        brobot.updateMotors();
        unblock();
        delayMicroseconds(3);
    }
}

void setup()
{
    Serial.begin(115200);
    Serial.println();
    Serial.println();
    Serial.println();
    delay(1000);

    dmp.begin();

    //setup pins
    pinMode(PIN_LED, OUTPUT);

    //dmp.begin();
    pinMode(PIN_DMP_INTERRUPT, INPUT);
    attachInterrupt(PIN_DMP_INTERRUPT, dmpDataReady, RISING);

    // Motor pins 
    pinMode(PIN_MOTOR_EN_A, OUTPUT);
    pinMode(PIN_MOTOR_EN_B, OUTPUT);
    pinMode(PIN_MOTOR_IN_1, OUTPUT);
    pinMode(PIN_MOTOR_IN_2, OUTPUT);
    pinMode(PIN_MOTOR_IN_3, OUTPUT);
    pinMode(PIN_MOTOR_IN_4, OUTPUT);

    // PWM channels
    ledcSetup(PIN_MOTOR_EN_A, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcAttachPin(PIN_MOTOR_EN_A, PWM_CHANNEL_MOTOR_A);
    ledcSetup(PWM_CHANNEL_MOTOR_B, PWM_FREQUENCY, PWM_RESOLUTION);
    ledcAttachPin(PIN_MOTOR_EN_B, PWM_CHANNEL_MOTOR_B);

    // Foward with PWM 100
    //digitalWrite(PIN_MOTOR_IN_1, HIGH);
    //digitalWrite(PIN_MOTOR_IN_2, LOW);
    //ledcWrite(PWM_CHANNEL_MOTOR_A, 100);

    // Encoder
    pinMode(PIN_ENCODER_1_GREEN, INPUT);
    pinMode(PIN_ENCODER_1_YELLOW, INPUT);
    pinMode(PIN_ENCODER_2_GREEN, INPUT);
    pinMode(PIN_ENCODER_2_YELLOW, INPUT);

    encoder1.attachHalfQuad(PIN_ENCODER_1_GREEN, PIN_ENCODER_1_YELLOW);
    encoder2.attachHalfQuad(PIN_ENCODER_2_GREEN, PIN_ENCODER_2_YELLOW);


#ifdef USE_REMOTE_CONTROL
    WiFi.mode(WIFI_STA);
    printMacAddress();
    Remote.begin(&brobot);
#else
    Serial.print(F("Connecting to WIFI with SSID '"));
    Serial.print(WIFI_SSID);
    Serial.println("'");
    
    WiFi.begin(WIFI_SSID, WIFI_PASSWORD);
    while(WiFi.status() != WL_CONNECTED){
        Serial.print(".");
        delay(100);
    }
    Serial.println();
        
    Serial.print("Connected with IP-Address ");
    Serial.print(WiFi.localIP().toString());
    ui.begin(&brobot, &Serial);
#endif
/*
    //start motor task on core 0, loop runs on core 1
    xTaskCreatePinnedToCore(
        DoMotorTask, //Task function
        "MotorTask", //Task name
        10000,       //stack depth
        NULL,        //parameters
        1,           //priority
        &motorTask,  //out: task handle
        1            //core
    );          
*/
    //start MPU task on core 1, loop runs on core 1
    xTaskCreatePinnedToCore(
        DoMPU,     //Task function
        "MPUTask", //Task name
        10000,     //stack depth
        NULL,      //parameters
        1,         //priority
        &mpuTask,  //out: task handle
        0          //core
    );
    //stop this task
    vTaskDelete(NULL);
}

void loop()
{
    //never called, this task is deleted before reaching loop
    /*bool a = digitalRead(PIN_ENCODER_1_GREEN);
    bool b = digitalRead(PIN_ENCODER_1_YELLOW);
    bool c = digitalRead(PIN_ENCODER_2_GREEN);
    bool d = digitalRead(PIN_ENCODER_2_YELLOW);
    Serial.print(a);
    Serial.print(b);
    Serial.print(c);
    Serial.print(d);
    Serial.println();*/
    delay(100);
}