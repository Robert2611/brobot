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
    dmp.update();
    TEST_ASSERT_FALSE(dmp.hasNewData());
    TEST_ASSERT_FLOAT_WITHIN(1e-3, -0.2, dmp.getAngle());
}

static void test_nothing_is_read_without_interrupt()
{
    DMP dmp;
    dmp.begin();
    fakeMpu().pushPacket(rotationY(0.2));
    dmp.update();
    TEST_ASSERT_EQUAL_FLOAT(0, dmp.getAngle());
}

static void test_overflow_clears_fifo()
{
    DMP dmp;
    dmp.begin();
    fakeMpu().fifo.resize(1024);
    dmp.setDataReady();
    dmp.update();
    TEST_ASSERT_EQUAL(0, fakeMpu().fifo.size());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_begin_enables_dmp);
    RUN_TEST(test_begin_reports_error);
    RUN_TEST(test_angle_is_read);
    RUN_TEST(test_nothing_is_read_without_interrupt);
    RUN_TEST(test_overflow_clears_fifo);
    return UNITY_END();
}
