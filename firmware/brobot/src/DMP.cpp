#include "DMP.h"

void DMP::begin(int pin_interrupt)
{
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

    mpu.resetFIFO();
    dataReady = false;
}

void DMP::update()
{
    //Main loop to read data from the dmp and calculate speed
    while (!dmpReady)
    {
        Serial.println("DMP Failed!");
        delay(500);
    }
    // wait for MPU interrupt or extra packet(s) available
    while (!(dataReady || fifoCount > packetSize))
        delay(1);
    // reset interrupt flag and get INT_STATUS byte
    dataReady = false;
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
    }
}

float DMP::getAngle()
{
    return ypr[0];
}

void DMP::setDataReady()
{
    dataReady = true;
}