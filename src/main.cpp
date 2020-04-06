#define __PGMSPACE_H_ 1
#include "I2Cdev.h"
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"
#include "Configuration.h"
#include "soc/timer_group_struct.h"
#include "soc/timer_group_reg.h"
#include "PID.h"
#include "Butterworth.h"
#include "Motor.h"

#define USE_BLUETOOTH

#ifdef USE_BLUETOOTH
#include "BluetoothSerial.h"
#include "Protocol.h"
BluetoothSerial SerialBT;
#else
#include "WiFi.h"
#include "WebServer.h"
const char *ssid = "ESP32";        // Enter SSID here
const char *password = "12345678"; //Enter Password here
IPAddress local_ip(192, 168, 1, 1);
IPAddress gateway(192, 168, 1, 1);
IPAddress subnet(255, 255, 255, 0);
WebServer server(80);
#endif

#define SAMPLING_RATE 100 //Hz

MPU6050 mpu;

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
TaskHandle_t communicationTask;
TaskHandle_t mpuTask;

float cutoff;
float rotationSpeed = 0;
volatile bool mpuInterrupt = false;
Butterworth filter;

long last_millis;
unsigned long pid_last_update_micros;
Motor motor1(PIN_M1_STEP, PIN_M1_DIR);
Motor motor2(PIN_M2_STEP, PIN_M2_DIR);

PID pidAccel;
PID pidAngle;
float v;

void setCutOffFrequency(float _cutoff)
{
    cutoff = _cutoff;
    float ratio = cutoff / SAMPLING_RATE;
    filter.calculateCoefficients(ratio);
}
void resetPID()
{
    pidAccel = PID();
    pidAccel.kp = 2;    //0.8;  //8
    pidAccel.ki = 0.02; //0;    //200; //100
    pidAccel.kd = 0.1;  //0.12; //0.05; //0.1
    pidAccel.i_max = 0.5;
    pidAccel.setpoint = 0;
    setCutOffFrequency(45);

    pidAngle.kp = 0.005; //0.005; //0.01;
    pidAngle.ki = 0.5;   //0.2;
    pidAngle.kd = 0;
    pidAngle.i_max = 10 / 180.0 * PI;
    pidAngle.setpoint = 0;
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
IRAM_ATTR void dmpDataReady()
{
    mpuInterrupt = true;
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

void updateSpeed()
{
    float angle = filter.filter(ypr[1]);
    if (fabs(angle) > 1)
    {
        motor1.setSpeed(0);
        motor2.setSpeed(0);
        pidAccel.error = 0;
        pidAccel.last_error = 0;
        pidAccel.error_integral = 0;
    }
    else
    {
        float dt = (micros() - pid_last_update_micros) / 1000000.0;
        pid_last_update_micros = micros();
        float last_speed = v;
        //speed in angle out
        updatePID(&pidAngle, dt, last_speed);
        pidAccel.setpoint = 0;
        //angle in speed out
        updatePID(&pidAccel, dt, angle);
        v += pidAccel.out * dt * 100;
        //limit speed to the max of the PIDs integral term
        if (fabs(pidAccel.out) > pidAccel.i_max)
            pidAccel.out = (pidAccel.out > 0) ? pidAccel.i_max : -pidAccel.i_max;
        v = constrain(v, -5, 5);
        motor1.setSpeed(v - rotationSpeed / 2);
        motor2.setSpeed(v + rotationSpeed / 2);

        Serial.print(last_speed);
        Serial.print(",");
        Serial.print(angle);
        Serial.print(",");
        Serial.print(pidAngle.out * 100);
        Serial.println();
    }
}

int counter = 0;

void DoMPU(void *parameters)
{
    mpu.resetFIFO();
    mpuInterrupt = false;
    for (;;)
    {
        //Main loop to read data from the dmp and calculate speed
        while (!dmpReady)
        {
            Serial.println("DMP Failed!");
            delay(500);
        }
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
            if (fifoCount > 0)
            {
                mpu.resetFIFO();
                Serial.println(F("FIFO not empty!"));
            }
            mpu.dmpGetQuaternion(&q, fifoBuffer);
            mpu.dmpGetGravity(&gravity, &q);
            mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);

            updateSpeed();
        }
        digitalWrite(PIN_LED, counter < 50 ? LOW : HIGH);
        if (counter == 100)
            counter = 0;
        else
            counter++;
    }
}

void DoCommunicationTask(void *parameters)
{
    for (;;)
    {
#ifdef USE_BLUETOOTH
        Protocol::update(&SerialBT);
#else
        server.handleClient();
#endif
        unblock();
        delay(2);
    }
}

void sendPID()
{
    String data = "<html><body>";
    data += "angle: " + String(pidAccel.setpoint) + "<br>";
    data += "kp: " + String(pidAccel.kp) + "<br>";
    data += "ki: " + String(pidAccel.ki) + "<br>";
    data += "kd: " + String(pidAccel.kd) + "<br>";
    data += "f: " + String(cutoff) + "<br>";
    data += "</body></html>";
#ifdef USE_BLUETOOTH
    SerialBT.print(data);
#else
    server.send(200, "text/plain", data);
#endif
}

#ifdef USE_BLUETOOTH
void onCommand(const char *command, int param_c, char **param_v)
{
    Serial.println(command);
    if (strcmp(command, "kp") == 0)
    {
        if (param_c == 1)
        {
            double new_value = atof(param_v[0]);
            pidAccel.kp = new_value;
            SerialBT.print("kp=");
            SerialBT.println(pidAccel.kp);
        }
    }
    if (strcmp(command, "ki") == 0)
    {
        if (param_c == 1)
        {
            double new_value = atof(param_v[0]);
            pidAccel.ki = new_value;
            SerialBT.print("ki=");
            SerialBT.println(pidAccel.ki);
        }
    }
    if (strcmp(command, "kd") == 0)
    {
        if (param_c == 1)
        {
            double new_value = atof(param_v[0]);
            pidAccel.kd = new_value;
            SerialBT.print("kd=");
            SerialBT.println(pidAccel.kd);
        }
    }
    if (strcmp(command, "f") == 0)
    {
        if (param_c == 1)
        {
            double new_value = atof(param_v[0]);
            if (abs(new_value) < 1000)
            {
                setCutOffFrequency(new_value);
                SerialBT.print("f=");
                SerialBT.println(new_value);
            }
        }
    }
    if (strcmp(command, "reset") == 0)
    {
        resetPID();
        SerialBT.println("PID has been reset");
    }
}
#else
void setupWifi()
{
    WiFi.softAP(ssid, password);
    WiFi.softAPConfig(local_ip, gateway, subnet);
    delay(100);

    server.on("/", [] {
        server.send(200, "text/html", "Test");
    });
    server.on("/angle/{}", [] {
        pidAngle.setpoint = server.pathArg(0).toFloat();
        sendPID();
    });
    server.on("/angle/{}/rotation/{}", [] {
        pidAngle.setpoint = server.pathArg(0).toFloat();
        rotationSpeed = server.pathArg(1).toFloat();
        sendPID();
    });
    server.onNotFound([] {
        server.send(404, "text/plain", "Not found");
    });
    server.on("/kp/{}", [] {
        double new_value = server.pathArg(0).toFloat();
        pidAccel.kp = new_value;
        sendPID();
    });
    server.on("/ki/{}", [] {
        double new_value = server.pathArg(0).toFloat();
        pidAccel.ki = new_value;
        sendPID();
    });
    server.on("/kd/{}", [] {
        double new_value = server.pathArg(0).toFloat();
        pidAccel.kd = new_value;
        sendPID();
    });
    server.on("/f/{}", [] {
        double new_value = server.pathArg(0).toFloat();
        setCutOffFrequency(new_value);
        sendPID();
    });
    server.on("/reset", [] {
        resetPID();
    });
    server.begin();
}
#endif

void setup()
{
    Serial.begin(115200);
    delay(200);
    //setup pins
    pinMode(PIN_LED, OUTPUT);
    Motor::initMotors();
    Motor::setMicrosteps(4);
    motor1.begin();
    motor2.begin();

    resetPID();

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

#ifdef USE_BLUETOOTH
    SerialBT.begin("BaBo");
    Protocol::setCommandHandler(onCommand);
#else
    setupWifi();
#endif
    pid_last_update_micros = millis();
    //stop this task
    vTaskDelete(NULL);
}

void loop()
{
    //never called, this task is deleted before reaching loop
}