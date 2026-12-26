
// toggle to switch between remote control and wifi
#define USE_REMOTE_CONTROL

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


// stop the motors if there is no new angle for this time
#define SENSOR_TIMEOUT_MILLIS 100

DMP dmp;
Brobot brobot(DMP_SAMPLING_RATE_HZ);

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
    uint32_t lastUpdateMillis = millis();
    for (;;)
    {
        //Main loop to read data from the dmp and calculate speed

#ifdef USE_REMOTE_CONTROL
        Remote.update();
#endif
        // wait for the next packet of the MPU
        if (!dmp.hasNewData() || !dmp.update())
        {
            // never keep driving without knowing the angle
            if ((uint32_t)millis() - lastUpdateMillis > SENSOR_TIMEOUT_MILLIS)
                brobot.stop();
            delay(1);
            continue;
        }
        lastUpdateMillis = millis();
        //run the PID
        brobot.updateSpeed(dmp.getAngle(), dmp.getAngleRate());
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

// the motors are not started, blink forever to show that a restart is needed
void blinkForever(int periodMillis)
{
    for (;;)
    {
        digitalWrite(PIN_LED, HIGH);
        delay(periodMillis / 2);
        digitalWrite(PIN_LED, LOW);
        delay(periodMillis / 2);
    }
}

void setup()
{
    Serial.begin(115200);
    Serial.println();
    Serial.println();
    Serial.println();
    delay(1000);
    //setup pins
    pinMode(PIN_LED, OUTPUT);

#ifdef ACCEL_OFFSETS
    const AccelOffsets offsets = ACCEL_OFFSETS;
    const AccelOffsets *accelOffsets = &offsets;
#else
    const AccelOffsets *accelOffsets = nullptr;
#endif
#ifdef CALIBRATE_ACCEL
    const bool calibrateAccel = true;
#else
    const bool calibrateAccel = false;
#endif
    if (!dmp.begin(accelOffsets, calibrateAccel))
    {
        Serial.println("Error initializing the sensor");
        blinkForever(200);
    }
    if (calibrateAccel)
    {
        Serial.println("Calibration done, copy the first three values to ACCEL_OFFSETS");
        blinkForever(2000);
    }
    pinMode(PIN_INTERRUPT, INPUT);
    attachInterrupt(PIN_INTERRUPT, dmpDataReady, RISING);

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
}