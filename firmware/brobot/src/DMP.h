#ifndef DMP_H
#define DMP_H

#include "I2Cdev.h"
#define __PGMSPACE_H_ 1
#include "MPU6050_6Axis_MotionApps20.h"
#include "Wire.h"


#define DMP_SAMPLING_RATE_HZ 100

// the DMP uses the gyro with a range of +-2000 degree per second
#define GYRO_LSB_PER_DEGREE 16.4f
#define CALIBRATION_LOOPS 6
#define FIFO_TIMEOUT_MICROS 5000
#define FIFO_MAX_PACKETS 4

struct AccelOffsets
{
    int16_t x, y, z;
};

class DMP
{
public:
    // The robot must not move during this call.
    // accelOffsets: nullptr to use the factory calibration
    // calibrateAccel: use the current orientation as angle zero and print the offsets
    bool begin(const AccelOffsets *accelOffsets = nullptr, bool calibrateAccel = false);
    // returns true if a new angle is available
    bool update();
    // angle in rad
    float getAngle();
    // angle in rad between the gravity calculated by the DMP and the accelerometer
    float getTiltError();
    // rotation around the vertical axis in rad, positive: right, slowly drifts
    float getYaw();
    // change of the angle in rad/s, measured by the gyro
    float getAngleRate();
    void setDataReady();
    bool hasNewData();

private:
    // MPU control/status vars
    uint8_t devStatus;      // return status after each device operation (0 = success, !0 = error)
    uint16_t packetSize;    // expected DMP packet size (default is 42 bytes)
    uint16_t fifoCount = 0;   // count of all bytes currently in FIFO
    uint8_t fifoBuffer[64]; // FIFO storage buffer
    // orientation/motion vars
    VectorInt16 accel;   // [x, y, z]            acceleration including gravity
    VectorInt16 gyro;    // [x, y, z]            rotation rate
    VectorFloat gravity; // [x, y, z]            gravity vector
    Quaternion q;        // [w, x, y, z]         quaternion container
    float euler[3];      // [psi, theta, phi]    Euler angle container
    float ypr[3] = {};    // [yaw, pitch, roll]   yaw/pitch/roll container and gravity vector

    MPU6050_6Axis_MotionApps20 mpu;
    // set by the interrupt
    volatile bool dataReady = false;
};
#endif