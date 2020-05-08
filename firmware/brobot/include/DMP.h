#ifndef DMP_H
#define DMP_H

#include "I2Cdev.h"
#define __PGMSPACE_H_ 1
#include "MotionApps20.h"
#include "Wire.h"

class DMP
{
public:
    void begin();
    void update();
    float getAngle();
    void setDataReady();
    bool isConnected();
    bool hasNewData();

private:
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

    MPU6050 mpu;
    bool dataReady = false;
};
#endif