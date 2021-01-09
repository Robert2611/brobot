#include <stdint.h>
#include "Configuration.h"
#include "soc/timer_group_struct.h"
#include "soc/timer_group_reg.h"
#include "PID.h"
#include "Butterworth.h"
#include "ESPUI.h"
#include <WiFi.h>
#include <DNSServer.h>
#include "Motor.h"
#include "DMP.h"

DMP angleSensor;

#include "FS.h"

#define SAMPLING_RATE 100 //Hz

float turnSpeedMultiplier = 2.0 / 100;
float velocityMultiplier = 4.0 / 100;

int selectedTurnSpeed = 1;
int selectedVelocity = 1;

//WIFI
const char *ssid = "BRobot";
IPAddress wifi_ip(192, 168, 4, 1);
const byte DNS_PORT = 53;
DNSServer dnsServer;
//END WIFI

TaskHandle_t motorTask;
TaskHandle_t communicationTask;
TaskHandle_t mpuTask;

float cutoff;
float turnSpeed = 0;
float v;
Butterworth filter;

long last_millis;
unsigned long pid_last_update_micros;

Motor motor1(PIN_M1_STEP, PIN_M1_DIR);
Motor motor2(PIN_M2_STEP, PIN_M2_DIR);

PID pidAngle;
PID pidVelocity;

int blinkCounter = 0;

IRAM_ATTR void dmpDataReady()
{
    angleSensor.setDataReady();
}
bool CreateWifiSoftAP()
{
    WiFi.disconnect();
    Serial.print(F("Initalize SoftAP "));
    bool SoftAccOK;
    SoftAccOK = WiFi.softAP(ssid);
    delay(2000); // Without delay I've seen the IP address blank
    WiFi.softAPConfig(wifi_ip, wifi_ip, IPAddress(255, 255, 255, 0));
    if (SoftAccOK)
    {
        /* Setup the DNS server redirecting all the domains to the apIP */
        dnsServer.setErrorReplyCode(DNSReplyCode::NoError);
        dnsServer.start(DNS_PORT, "*", wifi_ip);
        Serial.println(F("successful."));
        Serial.setDebugOutput(true); // Debug Output for WLAN on Serial Interface.
    }
    else
    {
        Serial.println(F("Soft AP Error."));
        Serial.println(ssid);
    }
    return SoftAccOK;
}
void setCutOffFrequency(float _cutoff)
{
    cutoff = _cutoff;
    float ratio = cutoff / SAMPLING_RATE;
    filter.calculateCoefficients(ratio);
}

void resetPID()
{
    pidAngle = PID();

    pidVelocity.kp = 10;
    pidVelocity.ki = 8;
    pidVelocity.kd = 0;
    pidVelocity.i_max = 5;
    pidVelocity.setpoint = 0;

    pidAngle.kp = 100;
    pidAngle.ki = 0; //2;
    pidAngle.kd = 15;
    pidAngle.i_max = 0; //0.5;
    pidAngle.setpoint = 0;
    setCutOffFrequency(45);
}

void updateSpeed()
{
    float angle = filter.filter(angleSensor.getAngle());
    if (fabs(angle) > 25 * PI / 180)
    {
        motor1.setSpeed(0);
        motor2.setSpeed(0);
        pidAngle.error = 0;
        pidAngle.last_error = 0;
        pidAngle.error_integral = 0;
        pidVelocity.error = 0;
        pidVelocity.last_error = 0;
        pidVelocity.error_integral = 0;
    }
    else
    {
        float dt = (micros() - pid_last_update_micros) / 1000000.0;
        pid_last_update_micros = micros();
        updatePID(&pidAngle, dt, angle);
        updatePID(&pidVelocity, dt, v);
        //accelerate
        double a = pidAngle.out - pidVelocity.out;
        v += a * dt;
        v = constrain(v, -2, 2);
        motor1.setSpeed(v - turnSpeed / 2);
        motor2.setSpeed(v + turnSpeed / 2);
        Serial.print(angle);
        Serial.print(",");
        Serial.print(v);
        Serial.print(",");
        Serial.println(a);
    }
}

void DoMPU(void *parameters)
{
    delay(1000);
    for (;;)
    {
        //Main loop to read data from the dmp and calculate speed

        // wait for MPU interrupt or extra packet(s) available
        while (!angleSensor.hasNewData())
            delay(1);
        angleSensor.update();
        //run the PID
        updateSpeed();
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
        motor1.update();
        motor2.update();
        unblock();
        delayMicroseconds(3);
    }
}

void DoCommunicationTask(void *parameters)
{
    for (;;)
    {
        dnsServer.processNextRequest();
        unblock();
        delay(3);
    }
}

int addSlider(const char *label, ControlColor color, float value, float min, float max, uint16_t parent, void (*callback)(Control *c, int i))
{
    int sliderId = ESPUI.addControl(ControlType::Slider, label, String((int)value), color, parent, callback);
    ESPUI.addControl(ControlType::Min, label, String(min), ControlColor::None, sliderId);
    ESPUI.addControl(ControlType::Max, label, String(max), ControlColor::None, sliderId);
    return sliderId;
}

void buildUI()
{
    uint16_t controlTab = ESPUI.addControl(ControlType::Tab, "Steuern", "Steuern");
    ESPUI.addControl(ControlType::Pad, "Control", String(), COLOR_PETERRIVER, controlTab,
                     [](Control *c, int i) {
                         //abs of the argument is always the button release
                         switch (i)
                         {
                             //left and right
                         case P_LEFT_UP:
                         case P_RIGHT_UP:
                             turnSpeed = 0;
                             break;
                         case P_LEFT_DOWN:
                             turnSpeed = -selectedTurnSpeed;
                             break;
                         case P_RIGHT_DOWN:
                             turnSpeed = selectedTurnSpeed;
                             break;
                         //forward and backward
                         case P_FOR_UP:
                         case P_BACK_UP:
                             pidVelocity.setpoint = 0;
                             break;
                         case P_FOR_DOWN:
                             pidVelocity.setpoint = selectedVelocity;
                             break;
                         case P_BACK_DOWN:
                             pidVelocity.setpoint = -selectedVelocity;
                             break;
                         }
                     });

    addSlider("Geschwindigkeit", COLOR_CARROT, selectedVelocity / velocityMultiplier, 0, 100, controlTab, [](Control *c, int i) {
        selectedVelocity = c->value.toInt() * velocityMultiplier;
    });
    addSlider("Rotation", COLOR_CARROT, selectedTurnSpeed / turnSpeedMultiplier, 0, 100, controlTab, [](Control *c, int i) {
        selectedTurnSpeed = c->value.toInt() * turnSpeedMultiplier;
    });

    uint16_t settingsTab = ESPUI.addControl(ControlType::Tab, "Einstellungen", "Einstellungen");

    addSlider("V kp", COLOR_CARROT, pidVelocity.kp, 0, 100, settingsTab, [](Control *c, int i) {
        pidVelocity.kp = c->value.toInt();
    });
    addSlider("V ki", COLOR_CARROT, pidVelocity.ki, 0, 100, settingsTab, [](Control *c, int i) {
        pidVelocity.kp = c->value.toInt();
    });
    addSlider("V kd", COLOR_CARROT, pidVelocity.kd, 0, 100, settingsTab, [](Control *c, int i) {
        pidVelocity.kp = c->value.toInt();
    });
    addSlider("V max integral", COLOR_CARROT, pidVelocity.kd, 0, 100, settingsTab, [](Control *c, int i) {
        pidVelocity.kp = c->value.toInt();
    });

    addSlider("A cutoff frequency", COLOR_EMERALD, cutoff, 0, 100, settingsTab, [](Control *c, int i) {
        setCutOffFrequency(c->value.toInt());
    });
    addSlider("A set", COLOR_EMERALD, pidAngle.setpoint, 0, 100, settingsTab, [](Control *c, int i) {
        pidAngle.setpoint = c->value.toInt();
    });
    addSlider("A kp", COLOR_EMERALD, pidAngle.kp, 0, 100, settingsTab, [](Control *c, int i) {
        pidAngle.kp = c->value.toInt();
    });
    addSlider("A ki", COLOR_EMERALD, pidAngle.ki, 0, 100, settingsTab, [](Control *c, int i) {
        pidAngle.ki = c->value.toInt();
    });
    addSlider("A kd", COLOR_EMERALD, pidAngle.kd, 0, 100, settingsTab, [](Control *c, int i) {
        pidAngle.kd = c->value.toInt();
    });
    addSlider("A max integral", COLOR_EMERALD, pidAngle.i_max, 0, 100, settingsTab, [](Control *c, int i) {
        pidAngle.i_max = c->value.toInt();
    });

    ESPUI.begin("BRobot");
    AsyncCallbackWebHandler *handler = new AsyncCallbackWebHandler();
    handler->onRequest([](AsyncWebServerRequest *r) {
        r->redirect("http://" + WiFi.softAPIP().toString() + "/");
        Serial.print("Redirect to ");
        Serial.println(WiFi.softAPIP().toString());
    });
    handler->setFilter(ON_AP_FILTER);
    ESPUI.server->addHandler(handler);
    //ESPUI.server->addHandler(new CaptiveRequestHandler()).setFilter(ON_AP_FILTER); //only when requested from AP
}

void setup()
{
    Serial.begin(115200);
    delay(1000);
    //setup pins
    pinMode(PIN_LED, OUTPUT);
    Motor::initMotors();
    Motor::setMicrosteps(4);
    motor1.begin();
    motor2.begin();

    resetPID();
    angleSensor.begin();
    pinMode(PIN_INTERRUPT, INPUT);
    attachInterrupt(PIN_INTERRUPT, dmpDataReady, RISING);

    CreateWifiSoftAP();
    buildUI();

    //start motor task on core 0, loop runs on core 1
    xTaskCreatePinnedToCore(DoMotorTask, //Task function
                            "MotorTask", //Task name
                            10000,       //stack depth
                            NULL,        //parameters
                            1,           //priority
                            &motorTask,  //out: task handle
                            1);          //core

    //start communication task on core 1, loop runs on core 1
    xTaskCreatePinnedToCore(DoCommunicationTask, //Task function
                            "CommunicationTask", //Task name
                            10000,               //stack depth
                            NULL,                //parameters
                            1,                   //priority
                            &communicationTask,  //out: task handle
                            0);                  //core
    //start MPU task on core 1, loop runs on core 1
    xTaskCreatePinnedToCore(DoMPU,     //Task function
                            "MPUTask", //Task name
                            10000,     //stack depth
                            NULL,      //parameters
                            1,         //priority
                            &mpuTask,  //out: task handle
                            0);        //core

    pid_last_update_micros = millis();
    Serial.println("end");
    //stop this task
    vTaskDelete(NULL);
}

void loop()
{
    //never called, this task is deleted before reaching loop
}