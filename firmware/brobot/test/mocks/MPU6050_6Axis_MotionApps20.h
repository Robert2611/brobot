// Replacement of the i2cdevlib driver. The state of the sensor is kept in
// fakeMpu(), the conversions are the same as in the original library.
#ifndef FAKE_MPU6050_H
#define FAKE_MPU6050_H

#include "Arduino.h"
#include <deque>

struct VectorInt16 { int16_t x = 0, y = 0, z = 0; };
struct VectorFloat { float x = 0, y = 0, z = 0; };
struct Quaternion { float w = 1, x = 0, y = 0, z = 0; };

struct FakeMpu
{
    static const int PACKET_SIZE = 42;

    uint8_t initResult = 0;
    bool initialized = false;
    bool dmpEnabled = false;
    uint8_t intStatus = 0x02;
    std::deque<uint8_t> fifo;
    int fifoResets = 0;
    int gyroCalibrations = 0;
    // registers of the gyro
    VectorInt16 rotation;
    int accelCalibrations = 0;
    int16_t gyroOffset[3] = {};
    // factory trim
    int16_t accelOffset[3] = {-1000, -2000, 1688};

    void resetOffsets()
    {
        const FakeMpu defaults;
        for (int i = 0; i < 3; i++)
        {
            gyroOffset[i] = defaults.gyroOffset[i];
            accelOffset[i] = defaults.accelOffset[i];
        }
    }

    void pushPacket(const Quaternion &q, const VectorInt16 &gyro = VectorInt16(),
                    const VectorInt16 &accel = VectorInt16())
    {
        rotation = gyro;
        uint8_t packet[PACKET_SIZE] = {};
        const float quaternion[4] = {q.w, q.x, q.y, q.z};
        for (int i = 0; i < 4; i++)
            write(packet + 4 * i, (int16_t)lroundf(quaternion[i] * 16384));
        // the scale of these values is not documented, they must not be used
        write(packet + 16, gyro.x / 16);
        write(packet + 20, gyro.y / 16);
        write(packet + 24, gyro.z / 16);
        write(packet + 28, accel.x);
        write(packet + 32, accel.y);
        write(packet + 36, accel.z);
        fifo.insert(fifo.end(), packet, packet + PACKET_SIZE);
    }

private:
    static void write(uint8_t *target, int16_t value)
    {
        target[0] = (uint16_t)value >> 8;
        target[1] = (uint16_t)value & 0xFF;
    }
};

inline FakeMpu &fakeMpu()
{
    static FakeMpu instance;
    return instance;
}

class MPU6050_6Axis_MotionApps20
{
public:
    void initialize() {}
    uint8_t dmpInitialize()
    {
        // the original resets the whole device, this clears all offsets
        fakeMpu().resetOffsets();
        fakeMpu().initialized = fakeMpu().initResult == 0;
        return fakeMpu().initResult;
    }
    void setXGyroOffset(int16_t value) { fakeMpu().gyroOffset[0] = value; }
    void setYGyroOffset(int16_t value) { fakeMpu().gyroOffset[1] = value; }
    void setZGyroOffset(int16_t value) { fakeMpu().gyroOffset[2] = value; }
    void setXAccelOffset(int16_t value) { fakeMpu().accelOffset[0] = value; }
    void setYAccelOffset(int16_t value) { fakeMpu().accelOffset[1] = value; }
    void setZAccelOffset(int16_t value) { fakeMpu().accelOffset[2] = value; }
    void CalibrateGyro(uint8_t = 15) { fakeMpu().gyroCalibrations += calibrationPossible(); }
    void CalibrateAccel(uint8_t = 15) { fakeMpu().accelCalibrations += calibrationPossible(); }
    void PrintActiveOffsets() {}
    void setDMPEnabled(bool enabled) { fakeMpu().dmpEnabled = enabled; }
    uint8_t getIntStatus() { return fakeMpu().intStatus; }
    uint16_t dmpGetFIFOPacketSize() { return FakeMpu::PACKET_SIZE; }
    uint16_t getFIFOCount() { return fakeMpu().fifo.size(); }
    void resetFIFO()
    {
        fakeMpu().fifo.clear();
        fakeMpu().fifoResets++;
    }
    void getFIFOBytes(uint8_t *data, uint8_t length)
    {
        for (int i = 0; i < length && !fakeMpu().fifo.empty(); i++)
        {
            data[i] = fakeMpu().fifo.front();
            fakeMpu().fifo.pop_front();
        }
    }
    uint8_t dmpGetQuaternion(Quaternion *q, const uint8_t *packet)
    {
        q->w = read(packet) / 16384.0f;
        q->x = read(packet + 4) / 16384.0f;
        q->y = read(packet + 8) / 16384.0f;
        q->z = read(packet + 12) / 16384.0f;
        return 0;
    }
    void getRotation(int16_t *x, int16_t *y, int16_t *z)
    {
        *x = fakeMpu().rotation.x;
        *y = fakeMpu().rotation.y;
        *z = fakeMpu().rotation.z;
    }
    uint8_t dmpGetGyro(VectorInt16 *v, const uint8_t *packet)
    {
        v->x = read(packet + 16);
        v->y = read(packet + 20);
        v->z = read(packet + 24);
        return 0;
    }
    uint8_t dmpGetAccel(VectorInt16 *v, const uint8_t *packet)
    {
        return dmpGetGyro(v, packet + 12);
    }
    uint8_t dmpGetGravity(VectorFloat *v, Quaternion *q)
    {
        v->x = 2 * (q->x * q->z - q->w * q->y);
        v->y = 2 * (q->w * q->x + q->y * q->z);
        v->z = q->w * q->w - q->x * q->x - q->y * q->y + q->z * q->z;
        return 0;
    }
    uint8_t dmpGetYawPitchRoll(float *data, Quaternion *q, VectorFloat *gravity)
    {
        data[0] = atan2(2 * q->x * q->y - 2 * q->w * q->z, 2 * q->w * q->w + 2 * q->x * q->x - 1);
        data[1] = atan2(gravity->x, sqrt(gravity->y * gravity->y + gravity->z * gravity->z));
        data[2] = atan2(gravity->y, gravity->z);
        if (gravity->z < 0)
            data[1] = (data[1] > 0 ? PI : -PI) - data[1];
        return 0;
    }

private:
    static bool calibrationPossible() { return fakeMpu().initialized && !fakeMpu().dmpEnabled; }
    static int16_t read(const uint8_t *data) { return (int16_t)((data[0] << 8) | data[1]); }
};
#endif
