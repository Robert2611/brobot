#include <stdint.h>
#include "Configuration.h"
#include "soc/timer_group_struct.h"
#include "soc/timer_group_reg.h"
#include <WiFi.h>
#include <DNSServer.h>
#include "DMP.h"
#include "UI.cpp"
#include <Brobot.h>
#include "FS.h"

DMP dmp;
Brobot brobot(DMP_SAMPLING_RATE_HZ);
UI ui(&brobot);

//WIFI
const char *ssid = "BRobot";
IPAddress wifi_ip(192, 168, 4, 1);
const byte DNS_PORT = 53;
DNSServer dnsServer;

TaskHandle_t motorTask;
TaskHandle_t communicationTask;
TaskHandle_t mpuTask;

int blinkCounter = 0;

// Interrupt: only set the flag, that new data is available
IRAM_ATTR void dmpDataReady()
{
    dmp.setDataReady();
}

bool CreateWifiSoftAP()
{
    Serial.print(F("Initalize SoftAP with ssid '"));
    Serial.print(ssid);
    Serial.print("' and Ip-Adress '");
    Serial.print(wifi_ip.toString());
    Serial.println("' ...");

    bool wasSoftApCreated;
    wasSoftApCreated = WiFi.softAP(ssid);
    delay(2000);
    WiFi.softAPConfig(wifi_ip, wifi_ip, IPAddress(255, 255, 255, 0));
    if (wasSoftApCreated)
    {
        /* Setup the DNS server redirecting all the domains to the apIP */
        dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
        dnsServer.start(DNS_PORT, "*", wifi_ip);
        // Debug Output for WLAN on Serial Interface.
        Serial.setDebugOutput(true); 
    }
    
    if (wasSoftApCreated)
        Serial.println(F("... successful."));
    else
        Serial.println(F("... failed!"));
    return wasSoftApCreated;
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
    delay(1000);
    //setup pins
    pinMode(PIN_LED, OUTPUT);

    dmp.begin();
    pinMode(PIN_INTERRUPT, INPUT);
    attachInterrupt(PIN_INTERRUPT, dmpDataReady, RISING);

    CreateWifiSoftAP();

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
    Serial.println("end");
    //stop this task
    vTaskDelete(NULL);
}

void loop()
{
    //never called, this task is deleted before reaching loop
}