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
    mpuIntStatus = mpu.getIntStatus();
    packetSize = mpu.dmpGetFIFOPacketSize();
    mpu.resetFIFO();
    dataReady = false;

    return true;
}

void DMP::update()
{
    if (!hasNewData())
        return;
    // reset interrupt flag and get INT_STATUS byte
    dataReady = false;
    mpuIntStatus = mpu.getIntStatus();
    fifoCount = mpu.getFIFOCount();
    // check for overflow (this should never happen unless our code is too inefficient)
    if ((mpuIntStatus & 0x10) || fifoCount == 1024)
    {
        // reset so we can continue cleanly
        mpu.resetFIFO();
        //Serial.println(F("FIFO overflow!"));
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
            //Serial.println(F("FIFO not empty!"));
        }
        mpu.dmpGetQuaternion(&q, fifoBuffer);
        mpu.dmpGetGravity(&gravity, &q);
        mpu.dmpGetYawPitchRoll(ypr, &q, &gravity);
    }
}

float DMP::getAngle()
{
    return ypr[1];
}

IRAM_ATTR void DMP::setDataReady()
{
    dataReady = true;
}

bool DMP::hasNewData()
{
    return dataReady || fifoCount > packetSize;
}