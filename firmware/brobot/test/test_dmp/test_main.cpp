#include <unity.h>
#include "DMP.h"

void setUp()
{
    fakeArduino() = FakeArduino();
    fakeMpu() = FakeMpu();
}
void tearDown() {}

// rotation around the y axis of the sensor
static Quaternion rotationY(float angle)
{
    Quaternion q;
    q.w = cos(angle / 2);
    q.y = sin(angle / 2);
    return q;
}

static Quaternion multiply(const Quaternion &a, const Quaternion &b)
{
    Quaternion q;
    q.w = a.w * b.w - a.x * b.x - a.y * b.y - a.z * b.z;
    q.x = a.w * b.x + a.x * b.w + a.y * b.z - a.z * b.y;
    q.y = a.w * b.y - a.x * b.z + a.y * b.w + a.z * b.x;
    q.z = a.w * b.z + a.x * b.y - a.y * b.x + a.z * b.w;
    return q;
}

static float readAngle(DMP &dmp, const Quaternion &q, const VectorInt16 &gyro)
{
    fakeMpu().pushPacket(q, gyro);
    dmp.setDataReady();
    TEST_ASSERT_TRUE(dmp.update());
    return dmp.getAngle();
}

static void test_begin_enables_dmp()
{
    DMP dmp;
    TEST_ASSERT_TRUE(dmp.begin());
    TEST_ASSERT_TRUE(fakeMpu().dmpEnabled);
    TEST_ASSERT_FALSE(dmp.hasNewData());
}

static void test_begin_reports_error()
{
    DMP dmp;
    fakeMpu().initResult = 1;
    TEST_ASSERT_FALSE(dmp.begin());
    TEST_ASSERT_FALSE(fakeMpu().dmpEnabled);
}

static void test_angle_is_read()
{
    DMP dmp;
    dmp.begin();
    fakeMpu().pushPacket(rotationY(0.2));
    dmp.setDataReady();
    TEST_ASSERT_TRUE(dmp.hasNewData());
    TEST_ASSERT_TRUE(dmp.update());
    TEST_ASSERT_FALSE(dmp.hasNewData());
    TEST_ASSERT_FLOAT_WITHIN(1e-3, -0.2, dmp.getAngle());
}

static void test_nothing_is_read_without_interrupt()
{
    DMP dmp;
    dmp.begin();
    fakeMpu().pushPacket(rotationY(0.2));
    TEST_ASSERT_FALSE(dmp.update());
    TEST_ASSERT_EQUAL_FLOAT(0, dmp.getAngle());
}

static void test_overflow_clears_fifo()
{
    DMP dmp;
    dmp.begin();
    fakeMpu().fifo.resize(1024);
    dmp.setDataReady();
    TEST_ASSERT_FALSE(dmp.update());
    TEST_ASSERT_EQUAL(0, fakeMpu().fifo.size());
}

static void test_gyro_is_calibrated_after_reset()
{
    DMP dmp;
    dmp.begin();
    TEST_ASSERT_EQUAL(1, fakeMpu().gyroCalibrations);
    TEST_ASSERT_EQUAL(0, fakeMpu().accelCalibrations);
    // factory calibration
    TEST_ASSERT_EQUAL(1688, fakeMpu().accelOffset[2]);
}

static void test_accel_offsets_survive_reset()
{
    DMP dmp;
    const AccelOffsets offsets = {1, 2, 3};
    dmp.begin(&offsets);
    TEST_ASSERT_EQUAL(1, fakeMpu().accelOffset[0]);
    TEST_ASSERT_EQUAL(2, fakeMpu().accelOffset[1]);
    TEST_ASSERT_EQUAL(3, fakeMpu().accelOffset[2]);
    TEST_ASSERT_EQUAL(0, fakeMpu().accelCalibrations);
}

static void test_accel_calibration_on_request()
{
    DMP dmp;
    dmp.begin(nullptr, true);
    TEST_ASSERT_EQUAL(1, fakeMpu().accelCalibrations);
}

static void test_latest_packet_is_used()
{
    DMP dmp;
    dmp.begin();
    fakeMpu().pushPacket(rotationY(0.1));
    fakeMpu().pushPacket(rotationY(0.2));
    fakeMpu().pushPacket(rotationY(0.3));
    dmp.setDataReady();
    TEST_ASSERT_TRUE(dmp.update());
    TEST_ASSERT_FLOAT_WITHIN(1e-3, -0.3, dmp.getAngle());
    TEST_ASSERT_EQUAL(0, fakeMpu().fifo.size());
}

static void test_missing_packet_does_not_block()
{
    DMP dmp;
    dmp.begin();
    dmp.setDataReady();
    TEST_ASSERT_FALSE(dmp.update());
    TEST_ASSERT_LESS_THAN(10, millis());
}

static void test_recovers_from_incomplete_packet()
{
    DMP dmp;
    dmp.begin();
    fakeMpu().fifo.resize(17);
    dmp.setDataReady();
    TEST_ASSERT_FALSE(dmp.update());
    fakeMpu().pushPacket(rotationY(0.2));
    dmp.setDataReady();
    TEST_ASSERT_TRUE(dmp.update());
    TEST_ASSERT_FLOAT_WITHIN(1e-3, -0.2, dmp.getAngle());
}

static void test_angle_rate_matches_change_of_angle()
{
    DMP dmp;
    dmp.begin();
    // some orientation with yaw, pitch and roll
    Quaternion start;
    start.w = 0.9;
    start.x = 0.15;
    start.y = -0.1;
    start.z = sqrt(1 - 0.81 - 0.0225 - 0.01);
    const float rates[][3] = {{0, 2, 0}, {2, 0, 0}, {0, 0, 2}, {1, -1.5, 0.7}};
    const float duration = 0.05;
    for (const float *rate : rates)
    {
        VectorInt16 gyro;
        gyro.x = lroundf(rate[0] * 180 / PI * 32768 / 2000);
        gyro.y = lroundf(rate[1] * 180 / PI * 32768 / 2000);
        gyro.z = lroundf(rate[2] * 180 / PI * 32768 / 2000);
        // rotate half of the duration in both directions
        float absolute = sqrt(rate[0] * rate[0] + rate[1] * rate[1] + rate[2] * rate[2]);
        float half = sin(absolute * duration / 4) / absolute;
        Quaternion forward;
        forward.w = cos(absolute * duration / 4);
        forward.x = rate[0] * half;
        forward.y = rate[1] * half;
        forward.z = rate[2] * half;
        Quaternion backward = forward;
        backward.w = -forward.w;
        float before = readAngle(dmp, multiply(start, backward), gyro);
        float after = readAngle(dmp, multiply(start, forward), gyro);
        readAngle(dmp, start, gyro);
        TEST_ASSERT_FLOAT_WITHIN(0.02, (after - before) / duration, dmp.getAngleRate());
    }
}

static void test_angle_rate_is_always_finite()
{
    DMP dmp;
    dmp.begin();
    VectorInt16 gyro;
    gyro.y = 1000;
    readAngle(dmp, rotationY(PI / 2), gyro);
    TEST_ASSERT_FLOAT_IS_DETERMINATE(dmp.getAngleRate());
}

static void test_yaw_is_positive_to_the_right()
{
    DMP dmp;
    dmp.begin();
    // z points upwards, so a positive rotation is to the left
    Quaternion q;
    q.w = cos(0.25);
    q.z = sin(0.25);
    readAngle(dmp, q, VectorInt16());
    TEST_ASSERT_FLOAT_WITHIN(1e-3, -0.5, dmp.getYaw());
}

static void test_tilt_error()
{
    DMP dmp;
    dmp.begin();
    VectorInt16 up, down;
    up.z = 8192;
    down.z = -8192;
    fakeMpu().pushPacket(Quaternion(), VectorInt16(), up);
    dmp.setDataReady();
    TEST_ASSERT_TRUE(dmp.update());
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0, dmp.getTiltError());
    // on its head, but the DMP still assumes to be upright
    fakeMpu().pushPacket(Quaternion(), VectorInt16(), down);
    dmp.setDataReady();
    TEST_ASSERT_TRUE(dmp.update());
    TEST_ASSERT_FLOAT_WITHIN(0.01, 0, dmp.getAngle());
    TEST_ASSERT_FLOAT_WITHIN(0.01, PI, dmp.getTiltError());
    // no acceleration at all: broken sensor
    fakeMpu().pushPacket(Quaternion());
    dmp.setDataReady();
    TEST_ASSERT_TRUE(dmp.update());
    TEST_ASSERT_FLOAT_WITHIN(0.01, PI, dmp.getTiltError());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_begin_enables_dmp);
    RUN_TEST(test_begin_reports_error);
    RUN_TEST(test_angle_is_read);
    RUN_TEST(test_nothing_is_read_without_interrupt);
    RUN_TEST(test_overflow_clears_fifo);
    RUN_TEST(test_gyro_is_calibrated_after_reset);
    RUN_TEST(test_accel_offsets_survive_reset);
    RUN_TEST(test_accel_calibration_on_request);
    RUN_TEST(test_latest_packet_is_used);
    RUN_TEST(test_missing_packet_does_not_block);
    RUN_TEST(test_recovers_from_incomplete_packet);
    RUN_TEST(test_angle_rate_matches_change_of_angle);
    RUN_TEST(test_angle_rate_is_always_finite);
    RUN_TEST(test_yaw_is_positive_to_the_right);
    RUN_TEST(test_tilt_error);
    return UNITY_END();
}
