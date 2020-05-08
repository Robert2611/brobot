#include "Configuration.h"
#include "soc/timer_group_struct.h"
#include "soc/timer_group_reg.h"
#include "PID.h"
#include "Butterworth.h"
#include "Motor.h"
#include "WiFi.h"
#include "FS.h"
#include "DMP.h"

DMP angleSensor;

//#include "ProtocolWifi.h"
//ProtocolWifi protocol;

#include "ProtocolBluetooth.h"
ProtocolBluetooth protocol;

#define SAMPLING_RATE 100 //Hz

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

void setCutOffFrequency(float _cutoff)
{
    cutoff = _cutoff;
    float ratio = cutoff / SAMPLING_RATE;
    filter.calculateCoefficients(ratio);
}

void resetPID()
{
    pidAngle = PID();
    pidAngle.kp = 200;
    pidAngle.ki = 0; //2;
    pidAngle.kd = 10;
    pidAngle.i_max = 0.5;
    pidAngle.setpoint = 0;
    setCutOffFrequency(45);

    pidVelocity.kp = 0;
    pidVelocity.ki = 100;
    pidVelocity.kd = 0.1;
    pidVelocity.i_max = 10;
    pidVelocity.setpoint = 0;
}

void updateSpeed()
{
    float angle = filter.filter(angleSensor.getAngle());
    if (fabs(angle) > 15 * PI / 180)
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
    }
}

void DoMPU(void *parameters)
{
    delay(1000);
    for (;;)
    {
        //Main loop to read data from the dmp and calculate speed
        while (!angleSensor.isConnected())
        {
            Serial.println("DMP Failed!");
            delay(500);
        }
        Serial.println("waiting");
        // wait for MPU interrupt or extra packet(s) available
        while (!angleSensor.hasNewData())
            delay(1);
        Serial.println("data");
        angleSensor.update();
        Serial.println("update");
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
        protocol.update();
        unblock();
        delay(2);
    }
}

void sendPID()
{
    String data;

    data += "v_set: " + String(pidVelocity.setpoint) + "\n";
    data += "v_kp: " + String(pidVelocity.kp) + "\n";
    data += "v_ki: " + String(pidVelocity.ki) + "\n";
    data += "v_kd: " + String(pidVelocity.kd) + "\n";
    data += "v_imax: " + String(pidVelocity.i_max) + "\n";

    data += "a_set: " + String(pidAngle.setpoint) + "\n";
    data += "a_kp: " + String(pidAngle.kp) + "\n";
    data += "a_ki: " + String(pidAngle.ki) + "\n";
    data += "a_kd: " + String(pidAngle.kd) + "\n";
    data += "a_imax: " + String(pidAngle.i_max) + "\n";
    data += "f: " + String(cutoff);

    protocol.print(data);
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
    Serial.println("Starting");
    angleSensor.begin();
    Serial.println("Interrupt");
    pinMode(PIN_INTERRUPT, INPUT);
    attachInterrupt(PIN_INTERRUPT, dmpDataReady, RISING);

    protocol.begin();
    protocol.addCommand("v_set", [](String parameter) {
        pidVelocity.setpoint = parameter.toFloat();
        sendPID();
    });
    protocol.addCommand("v_kp", [](String parameter) {
        pidVelocity.kp = parameter.toFloat();
        sendPID();
    });
    protocol.addCommand("v_ki", [](String parameter) {
        pidVelocity.ki = parameter.toFloat();
        sendPID();
    });
    protocol.addCommand("v_kd", [](String parameter) {
        pidVelocity.kd = parameter.toFloat();
        sendPID();
    });
    protocol.addCommand("v_imax", [](String parameter) {
        pidVelocity.i_max = parameter.toFloat();
        sendPID();
    });
    protocol.addCommand("a_f", [](String parameter) {
        double new_value = parameter.toFloat();
        setCutOffFrequency(new_value);
        sendPID();
    });
    protocol.addCommand("a_set", [](String parameter) {
        pidAngle.setpoint = parameter.toFloat();
        sendPID();
    });
    protocol.addCommand("a_kp", [](String parameter) {
        pidAngle.kp = parameter.toFloat();
        sendPID();
    });
    protocol.addCommand("a_ki", [](String parameter) {
        pidAngle.ki = parameter.toFloat();
        sendPID();
    });
    protocol.addCommand("a_kd", [](String parameter) {
        pidAngle.kd = parameter.toFloat();
        sendPID();
    });
    protocol.addCommand("a_imax", [](String parameter) {
        pidAngle.i_max = parameter.toFloat();
        sendPID();
    });
    protocol.addCommand("a_imax", [](String parameter) {
        pidAngle.i_max = parameter.toFloat();
        sendPID();
    });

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
    //stop this task
    vTaskDelete(NULL);
}

void loop()
{
    //never called, this task is deleted before reaching loop
}