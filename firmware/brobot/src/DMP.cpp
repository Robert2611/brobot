#include "DMP.h"

bool DMP::begin(const AccelOffsets *accelOffsets, bool calibrateAccel)
{
    Wire.begin();
    //fast mode 400kHz needed for DMP read rate of 100Hz
    Wire.setClock(400000);

    mpu.initialize();

    devStatus = mpu.dmpInitialize();
    // make sure it worked (returns 0 if so)
    if (devStatus != 0)
        return false;

    // dmpInitialize resets the sensor, so the offsets have to be set afterwards
    if (accelOffsets != nullptr)
    {
        mpu.setXAccelOffset(accelOffsets->x);
        mpu.setYAccelOffset(accelOffsets->y);
        mpu.setZAccelOffset(accelOffsets->z);
    }
    if (calibrateAccel)
        mpu.CalibrateAccel(CALIBRATION_LOOPS);
    // the gyro offset depends on the temperature, so it is measured at each start
    mpu.CalibrateGyro(CALIBRATION_LOOPS);
    if (calibrateAccel)
        mpu.PrintActiveOffsets();

    mpu.setDMPEnabled(true);
    mpu.getIntStatus();
    packetSize = mpu.dmpGetFIFOPacketSize();
    mpu.resetFIFO();
    dataReady = false;

    return true;
}

bool DMP::update()
{
    if (!dataReady)
        return false;
    dataReady = false;

    // wait until only complete packets are available, should be a VERY short wait
    uint32_t start = micros();
    fifoCount = mpu.getFIFOCount();
    while (fifoCount == 0 || fifoCount % packetSize != 0)
    {
        if ((uint32_t)micros() - start > FIFO_TIMEOUT_MICROS)
        {
            // incomplete packet, start from the beginning
            if (fifoCount != 0)
                mpu.resetFIFO();
            return false;
        }
        delayMicroseconds(100);
        fifoCount = mpu.getFIFOCount();
    }
    // far too late or invalid count, waiting for the next packet is faster
    if (fifoCount > FIFO_MAX_PACKETS * packetSize)
    {
        mpu.resetFIFO();
        return false;
    }
    // only the latest packet is relevant
    for (; fifoCount > 0; fifoCount -= packetSize)
        mpu.getFIFOBytes(fifoBuffer, packetSize);

    mpu.dmpGetQuaternion(&q, fifoBuffer);
    // Read from the registers: their scale is defined by the datasheet, the one of
    // the gyro values in the packet of the DMP is not documented.
    mpu.getRotation(&gyro.x, &gyro.y, &gyro.z);
    mpu.dmpGetAccel(&accel, fifoBuffer);
    mpu.dmpGetGravity(&gravity, &q);
    mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    return true;
}

float DMP::getAngle()
{
    return ypr[1];
}

float DMP::getTiltError()
{
    float length = sqrt((float)accel.x * accel.x + (float)accel.y * accel.y + (float)accel.z * accel.z)
                   * sqrt(gravity.x * gravity.x + gravity.y * gravity.y + gravity.z * gravity.z);
    // sensor does not deliver useful data
    if (!(length > 1000))
        return PI;
    float cosine = (accel.x * gravity.x + accel.y * gravity.y + accel.z * gravity.z) / length;
    return acos(constrain(cosine, -1.0f, 1.0f));
}

float DMP::getYaw()
{
    return ypr[0];
}

float DMP::getAngleRate()
{
    // time derivative of the pitch angle, for an upright robot this is just -gyro.y
    float yz = sqrt(gravity.y * gravity.y + gravity.z * gravity.z);
    // not defined for +-90 degree
    if (yz < 0.01)
        return 0;
    return (gyro.z * gravity.y - gyro.y * gravity.z) / yz / GYRO_LSB_PER_DEGREE * PI / 180;
}

IRAM_ATTR void DMP::setDataReady()
{
    dataReady = true;
}

bool DMP::hasNewData()
{
    return dataReady;
}