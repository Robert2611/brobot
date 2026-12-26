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
    return UNITY_END();
}
