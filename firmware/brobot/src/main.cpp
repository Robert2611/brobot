#include "Configuration.h"
#include "soc/timer_group_struct.h"
#include "soc/timer_group_reg.h"
#include "PID.h"
#include "Butterworth.h"
#include "Motor.h"
#include "WiFi.h"
#include "FS.h"
#include "DMP.h"

//uncomment to print current paramter values with every command
//#define PRINT_PARAMETERS
//uncomment to switch to bluetooth for tuning parameters
//#define TUNING_MODE

DMP angleSensor;

#ifdef TUNING_MODE
#include "ProtocolBluetooth.h"
ProtocolBluetooth protocol;
#else
#include "ProtocolWifi.h"
ProtocolWifi protocol;
#endif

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

    pidVelocity.kp = 10;
    pidVelocity.ki = 8;
    pidVelocity.kd = 0;
    pidVelocity.i_max = 5;
    pidVelocity.setpoint = 0;

    pidAngle.kp = 100;
    pidAngle.ki = 0; //2;
    pidAngle.kd = 15;
    pidAngle.i_max = 0.5;
    pidAngle.setpoint = 0;
    setCutOffFrequency(45);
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
        protocol.update();
        unblock();
        delay(2);
    }
}

void sendPID()
{
    String data = "";
#ifdef PRINT_PARAMETERS
#ifndef TUNING_MODE
    data += "<html><body><pre>";
#endif
    data += "v_set\t" + String(pidVelocity.setpoint) + "\r\n";
    data += "v_kp\t" + String(pidVelocity.kp) + "\r\n";
    data += "v_ki\t" + String(pidVelocity.ki) + "\r\n";
    data += "v_kd\t" + String(pidVelocity.kd) + "\r\n";
    data += "v_imax\t" + String(pidVelocity.i_max) + "\r\n";
    data += "a_set\t" + String(pidAngle.setpoint) + "\r\n";
    data += "a_kp\t" + String(pidAngle.kp) + "\r\n";
    data += "a_ki\t" + String(pidAngle.ki) + "\r\n";
    data += "a_kd\t" + String(pidAngle.kd) + "\r\n";
    data += "a_imax\t" + String(pidAngle.i_max) + "\r\n";
    data += "a_f\t" + String(cutoff) + "\r\n";
    data += "turn\t" + String(turnSpeed) + "\r\n";
#ifndef TUNING_MODE
    data += "</pre></body></html>";
#endif
#endif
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
    angleSensor.begin();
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
    protocol.addCommand("turn", [](String parameter) {
        turnSpeed = parameter.toFloat();
        sendPID();
    });
    protocol.addCommand("print", [](String parameter) {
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
    Serial.println("end");
    //stop this task
    vTaskDelete(NULL);
}

void loop()
{
    //never called, this task is deleted before reaching loop
}