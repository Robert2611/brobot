#define __PGMSPACE_H_ 1
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"
#include "Configuration.h"
#include "soc/timer_group_struct.h"
#include "soc/timer_group_reg.h"
#include "PID.h"
#include "Butterworth.h"
#include <WiFi.h>
#include <WebServer.h>

#define SAMPLING_RATE 100 //Hz

MPU6050 mpu;

const char *ssid = "ESP32";        // Enter SSID here
const char *password = "12345678"; //Enter Password here
IPAddress local_ip(192, 168, 1, 1);
IPAddress gateway(192, 168, 1, 1);
IPAddress subnet(255, 255, 255, 0);

WebServer server(80);

// MPU control/status vars
bool dmpReady = false;  // set true if DMP init was successful
uint8_t mpuIntStatus;   // holds actual interrupt status byte from MPU
uint8_t devStatus;      // return status after each device operation (0 = success, !0 = error)
uint16_t packetSize;    // expected DMP packet size (default is 42 bytes)
uint16_t fifoCount;     // count of all bytes currently in FIFO
uint8_t fifoBuffer[64]; // FIFO storage buffer
// orientation/motion vars
VectorFloat gravity; // [x, y, z]            gravity vector
Quaternion q;        // [w, x, y, z]         quaternion container
float euler[3];      // [psi, theta, phi]    Euler angle container
float ypr[3];        // [yaw, pitch, roll]   yaw/pitch/roll container and gravity vector

TaskHandle_t motorTask;
TaskHandle_t wifiTask;
TaskHandle_t mpuTask;
unsigned long motorLastStepMicros;
unsigned long motorStepPeriod;
float currentSpeed;
bool motorHold = true;
bool motorDirection;
bool motorDirectionChanged;
volatile bool mpuInterrupt = false;
byte microsteps;
Butterworth filter;

long last_millis;
unsigned long pid_last_update_millis;

PID pid;

void resetPID()
{
    pid = PID();
    pid.kp = 8;
    pid.ki = 100;
    pid.kd = 0.1;
    pid.i_max = 10;
    pid.setpoint = 0;
}

IRAM_ATTR void dmpDataReady()
{
    mpuInterrupt = true;
}

void setCutOffFrequency(float cutoff)
{
    float ratio = cutoff / SAMPLING_RATE;
    filter.calculateCoefficients(ratio);
}

void setSpeed(float speed)
{
    currentSpeed = speed;
    if (!motorDirectionChanged)
    {
        bool dir_temp = (speed > 0);
        motorDirectionChanged = (motorDirection != dir_temp);
        motorDirection = dir_temp;
    }
    float freq = fabs(speed) * FULLSTEPS_PER_ROATION * microsteps;
    motorHold = freq < 0.01;
    if (!motorHold)
        motorStepPeriod = (unsigned long)1E6 / freq;
    //absolute maximum for DRV8825 is 4us between steps
    if (motorStepPeriod < 6)
        motorStepPeriod = 6;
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
        if (!motorHold && (micros() > motorLastStepMicros + motorStepPeriod))
        {
            motorLastStepMicros = micros();
            if (motorDirectionChanged)
            {
                motorDirectionChanged = false;
                digitalWrite(PIN_M1_DIR, motorDirection);
                digitalWrite(PIN_M2_DIR, motorDirection);
            }
            digitalWrite(PIN_M1_STEP, HIGH);
            digitalWrite(PIN_M2_STEP, HIGH);
            //1.9us is minimum according to datasheet of DRV8825
            delayMicroseconds(3);
            digitalWrite(PIN_M1_STEP, LOW);
            digitalWrite(PIN_M2_STEP, LOW);
        }
        unblock();
        delayMicroseconds(3);
    }
}

void updateSpeed()

{
    float dt = (millis() - pid_last_update_millis) / 1000.0;
    pid_last_update_millis = millis();
    float angle = filter.filter(ypr[1]);
    updatePID(&pid, dt, angle);
    // Serial.print(ypr[1]);
    // Serial.print(",");
    // Serial.println(angle);
    //limit speed to the max of the PIDs integral term
    float speed = pid.out;
    if (abs(speed) > pid.i_max)
        speed = pid.i_max * (speed > 0 ? 1 : -1);
    setSpeed(speed);
}

void DoMPU(void *parameters)
{
    for (;;)
    {
        //Main loop to read data from the dmp and calculate speed
        if (!dmpReady)
            return;
        // wait for MPU interrupt or extra packet(s) available
        while (!(mpuInterrupt || fifoCount > packetSize))
            delay(1);
        // reset interrupt flag and get INT_STATUS byte
        mpuInterrupt = false;
        mpuIntStatus = mpu.getIntStatus();
        fifoCount = mpu.getFIFOCount();
        // check for overflow (this should never happen unless our code is too inefficient)
        if ((mpuIntStatus & 0x10) || fifoCount == 1024)
        {
            // reset so we can continue cleanly
            mpu.resetFIFO();
            Serial.println(F("FIFO overflow!"));
        }
        else if (mpuIntStatus & 0x02)
        {
            // wait for correct available data length, should be a VERY short wait
            while (fifoCount < packetSize)
                fifoCount = mpu.getFIFOCount();
            // read a packet from FIFO
            mpu.getFIFOBytes(fifoBuffer, packetSize);
            // track FIFO count here in case there is > 1 packet available
            // (this lets us immediately read more without waiting for an interrupt)
            fifoCount -= packetSize;
            mpu.dmpGetQuaternion(&q, fifoBuffer);
            mpu.dmpGetGravity(&gravity, &q);
            mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

            updateSpeed();
            //output the data
            if (millis() > last_millis + 100)
            {
                last_millis = millis();
            }
        }
    }
}

void DoWifiTask(void *parameters)
{
    for (;;)
    {
        server.handleClient();
        unblock();
        delay(2);
    }
}

void setMicrostep(byte count)
{
    byte exponent = 0;
    if (count >= 32)
        exponent = 5;
    else if (count >= 16)
        exponent = 4;
    else if (count >= 8)
        exponent = 3;
    else if (count >= 4)
        exponent = 2;
    else if (count >= 2)
        exponent = 1;
    bool M0 = 1 & (exponent >> 0);
    bool M1 = 1 & (exponent >> 1);
    bool M2 = 1 & (exponent >> 2);
    digitalWrite(PIN_MICROSTEP_0, M0);
    digitalWrite(PIN_MICROSTEP_1, M1);
    digitalWrite(PIN_MICROSTEP_2, M2);
    //this will make sure to only set valid microsteps
    microsteps = 1 << exponent;
}

void setup()
{
    Serial.begin(115200);
    delay(200);
    //setup pins
    pinMode(PIN_LED, OUTPUT);
    pinMode(PIN_M1_STEP, OUTPUT);
    pinMode(PIN_M1_DIR, OUTPUT);
    pinMode(PIN_M2_STEP, OUTPUT);
    pinMode(PIN_M2_DIR, OUTPUT);

    pinMode(PIN_ENABLE, OUTPUT);
    digitalWrite(PIN_ENABLE, LOW);

    pinMode(PIN_MICROSTEP_0, OUTPUT);
    pinMode(PIN_MICROSTEP_1, OUTPUT);
    pinMode(PIN_MICROSTEP_2, OUTPUT);

    setMicrostep(4);

    Wire.begin();
    //fast mode 400kHz needed for DMP read rate of 100Hz
    Wire.setClock(400000);

    mpu.initialize();
    // supply your own gyro offsets here, scaled for min sensitivity
    //mpu.setFullScaleGyroRange(MPU6050_GYRO_FS_2000);
    mpu.setXGyroOffset(0);
    mpu.setYGyroOffset(0);
    mpu.setZGyroOffset(22);
    mpu.setZAccelOffset(1400);

    setCutOffFrequency(20);

    devStatus = mpu.dmpInitialize();
    // make sure it worked (returns 0 if so)
    if (devStatus == 0)
    {
        mpu.setDMPEnabled(true);
        attachInterrupt(PIN_INTERRUPT, dmpDataReady, RISING);
        mpuIntStatus = mpu.getIntStatus();
        dmpReady = true;
        packetSize = mpu.dmpGetFIFOPacketSize();
        mpu.resetFIFO();
    }
    else
    {
        // ERROR!
        // 1 = initial memory load failed
        // 2 = DMP configuration updates failed
        // (if it's going to break, usually the code will be 1)
        Serial.print(F("DMP Initialization failed (code "));
        Serial.print(devStatus);
        Serial.println(F(")"));
    }
    resetPID();
    motorLastStepMicros = micros();
    //start motor task on core 0, loop runs on core 1
    xTaskCreatePinnedToCore(DoMotorTask, //Task function
                            "MotorTask", //Task name
                            10000,       //stack depth
                            NULL,        //parameters
                            1,           //priority
                            &motorTask,  //out: task handle
                            1);          //core

    //start wifi task on core 1, loop runs on core 1
    xTaskCreatePinnedToCore(DoWifiTask, //Task function
                            "WifiTask", //Task name
                            10000,      //stack depth
                            NULL,       //parameters
                            1,          //priority
                            &wifiTask,  //out: task handle
                            0);         //core
    //start MPU task on core 1, loop runs on core 1
    xTaskCreatePinnedToCore(DoMPU,     //Task function
                            "MPUTask", //Task name
                            10000,     //stack depth
                            NULL,      //parameters
                            1,         //priority
                            &mpuTask,  //out: task handle
                            0);        //core

    WiFi.softAP(ssid, password);
    WiFi.softAPConfig(local_ip, gateway, subnet);
    delay(100);

    server.on("/", [] {
        server.send(200, "text/html", "Test");
    });
    server.on("/angle/{}", [] {
        pid.setpoint = server.pathArg(0).toFloat();
        server.send(200, "text/plain", "New angle: " + String(pid.setpoint));
    });
    server.onNotFound([] {
        server.send(404, "text/plain", "Not found");
    });
    server.on("/kp/{}", [] {
        double new_value = server.pathArg(0).toFloat();
        if (new_value != 0)
            pid.kp = new_value;
    });
    server.on("/ki/{}", [] {
        double new_value = server.pathArg(0).toFloat();
        pid.ki = new_value;
    });
    server.on("/kd/{}", [] {
        double new_value = server.pathArg(0).toFloat();
        if (abs(new_value) < 10)
            pid.kd = new_value;
    });
    server.on("/f/{}", [] {
        double new_value = server.pathArg(0).toFloat();
        if (abs(new_value) < 1000)
            setCutOffFrequency(new_value);
    });
    server.on("/reset", [] {
        resetPID();
    });
    server.begin();

    pid_last_update_millis = millis();
    vTaskDelete(NULL);
}

void loop()
{
    //never called, this task is deleted before reaching loop
}

void printYPR()
{
    Serial.print("YPR");
    Serial.print(ypr[0] * 180 / PI);
    Serial.print(",");
    Serial.print(ypr[1] * 180 / PI);
    Serial.print(",");
    Serial.println(ypr[2] * 180 / PI);
}