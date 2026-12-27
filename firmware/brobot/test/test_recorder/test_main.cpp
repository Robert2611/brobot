#include <unity.h>
#include "Pendulum.h"
#include "WebProtocol.h"

typedef Recorder::State State;

static Brobot *brobot;
static DriveControl *control;
static Pendulum pendulum;
static WebProtocol protocol;

void setUp()
{
    fakeArduino() = FakeArduino();
    brobot = new Brobot(100);
    brobot->begin();
    control = new DriveControl();
    control->begin(brobot);
    protocol.begin(brobot, control);
    pendulum = Pendulum();
    pendulum.run(*brobot, 2);
}

void tearDown()
{
    delete control;
    delete brobot;
}

static void checkState(State expected)
{
    TEST_ASSERT_EQUAL((int)expected, (int)brobot->recorder.getState());
}

static std::string readCsv(size_t chunk)
{
    std::string csv;
    std::string buffer(chunk, 0);
    while (size_t length = brobot->recorder.readCsv(&buffer[0], chunk, csv.size()))
        csv.append(buffer, 0, length);
    return csv;
}

static void test_recording()
{
    checkState(State::Empty);
    protocol.handleMessage("s a_kd 20");
    protocol.handleMessage("r");
    checkState(State::Running);
    double maxTilt = 0;
    double maxVelocity = 0;
    for (int i = 0; i < 1999; i++)
    {
        pendulum.step(*brobot);
        maxTilt = fmax(maxTilt, fabs(pendulum.tilt));
        maxVelocity = fmax(maxVelocity, fabs(brobot->getVelocity()));
    }
    checkState(State::Running);
    pendulum.step(*brobot);
    checkState(State::Done);
    // the pulses are visible, but the robot stays far away from its limits
    TEST_ASSERT_GREATER_THAN_FLOAT(1, maxTilt * 180 / PI);
    TEST_ASSERT_LESS_THAN_FLOAT(8, maxTilt * 180 / PI);
    TEST_ASSERT_LESS_THAN_FLOAT(1.5, maxVelocity);

    std::string csv = readCsv(1000);
    TEST_ASSERT_EQUAL(brobot->recorder.getCsvSize(), csv.size());
    // does not depend on the size of the parts
    TEST_ASSERT_TRUE(csv == readCsv(7));
    TEST_ASSERT_TRUE(csv == readCsv(100000));
    TEST_ASSERT_EQUAL(0, csv.find("# v_kp=12.00 "));
    TEST_ASSERT_TRUE(csv.find(" a_kd=20.00 ") != std::string::npos);
    int lines = 0;
    for (char character : csv)
        lines += character == '\n';
    TEST_ASSERT_EQUAL(2002, lines);
    float period, angle, rate, setpoint, velocity, excitation;
    std::string last = csv.substr(csv.rfind('\n', csv.size() - 2) + 1);
    TEST_ASSERT_EQUAL(6, sscanf(last.c_str(), "%f,%f,%f,%f,%f,%f", &period, &angle, &rate, &setpoint, &velocity, &excitation));
    TEST_ASSERT_FLOAT_WITHIN(0.01, 10, period);
    TEST_ASSERT_FLOAT_WITHIN(0.0002, brobot->getAngle(), angle);
    TEST_ASSERT_FLOAT_WITHIN(0.0002, brobot->getVelocity(), velocity);
    // no pulses after the recording
    TEST_ASSERT_EQUAL_FLOAT(0, brobot->recorder.getExcitation());
}

static void test_extreme_values_do_not_break_the_format()
{
    Recorder &recorder = brobot->recorder;
    recorder.start("test");
    recorder.add(0, 0, 0, 0, 0);
    fakeArduino().nowMicros += 1000000;
    recorder.add(-100, -100, -100, -100, -100);
    recorder.abort();
    std::string csv = readCsv(64);
    TEST_ASSERT_TRUE(csv.find("65.535,-3.2767,-32.767,-3.2767,-3.2767,-32.767\n") != std::string::npos);
    TEST_ASSERT_EQUAL('\n', csv.back());
}

static void test_aborted_when_falling()
{
    protocol.handleMessage("r");
    pendulum.run(*brobot, 1);
    brobot->updateSpeed(1, 0);
    checkState(State::Aborted);
    TEST_ASSERT_EQUAL(100, brobot->recorder.getCount());
    // not started while the robot does not balance
    protocol.handleMessage("r");
    brobot->updateSpeed(1, 0);
    checkState(State::Aborted);
    TEST_ASSERT_EQUAL(0, brobot->recorder.getCount());
}

static void test_can_be_repeated()
{
    protocol.handleMessage("r");
    pendulum.run(*brobot, 21);
    checkState(State::Done);
    protocol.handleMessage("r");
    checkState(State::Running);
    pendulum.run(*brobot, 1);
    // ignored while running
    protocol.handleMessage("r");
    pendulum.run(*brobot, 1);
    TEST_ASSERT_EQUAL(200, brobot->recorder.getCount());
}

int main()
{
    UNITY_BEGIN();
    RUN_TEST(test_recording);
    RUN_TEST(test_extreme_values_do_not_break_the_format);
    RUN_TEST(test_aborted_when_falling);
    RUN_TEST(test_can_be_repeated);
    return UNITY_END();
}
