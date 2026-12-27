#include "Recorder.h"
#include <cmath>
#include <cstdio>
#include <cstring>

// resolution of the stored values
static const float ANGLE_SCALE = 10000;
static const float RATE_SCALE = 1000;
static const float VELOCITY_SCALE = 10000;
static const float EXCITATION_SCALE = 1000;

// all lines have the same length, so the position of each one is known
static const char COLUMNS[] = "period_ms,angle_rad,rate_rad_s,setpoint_rev_s,velocity_rev_s,excitation_rev_s2\n";
static const char LINE_FORMAT[] = "%6.3f,%7.4f,%7.3f,%7.4f,%7.4f,%7.3f\n";
static const size_t LINE_LENGTH = 6 + 5 * 8 + 1;

// the first part is not disturbed to see how still the robot stands
static const int QUIET_SAMPLES = 400;
static const int PULSE_INTERVAL = 150;
static const float PULSE_ACCELERATION = 4;
// length of the pulses in samples, the sign is the direction
static const int8_t PULSES[] = {8, -8, -14, 14, 5, -14, 8, 5, -8, -5, 14};

bool Recorder::start(const std::string &description)
{
    if (getState() == State::Running)
        return false;
    header = "# " + description + "\n" + COLUMNS;
    // must be the last one, add() runs in another task
    startRequested = true;
    return true;
}

float Recorder::getExcitation() const
{
    int index = getCount() - QUIET_SAMPLES;
    if (getState() != State::Running || index < 0)
        return 0;
    int pulse = index / PULSE_INTERVAL;
    if (pulse >= (int)sizeof(PULSES) || index % PULSE_INTERVAL >= abs(PULSES[pulse]))
        return 0;
    return PULSES[pulse] > 0 ? PULSE_ACCELERATION : -PULSE_ACCELERATION;
}

int16_t Recorder::pack(float value, float scale)
{
    return lroundf(constrain(value * scale, -32767.0f, 32767.0f));
}

void Recorder::add(float angle, float angleRate, float setpoint, float velocity, float excitation)
{
    uint32_t now = micros();
    uint32_t period = now - lastMicros;
    lastMicros = now;
    if (startRequested)
    {
        count = 0;
        state = State::Running;
        startRequested = false;
        period = 0;
    }
    if (state != State::Running)
        return;
    samples[count] = {(uint16_t)(period < 65535 ? period : 65535), pack(angle, ANGLE_SCALE),
                      pack(angleRate, RATE_SCALE), pack(setpoint, VELOCITY_SCALE),
                      pack(velocity, VELOCITY_SCALE), pack(excitation, EXCITATION_SCALE)};
    count = count + 1;
    if (count == RECORDER_SAMPLES)
        state = State::Done;
}

void Recorder::abort()
{
    if (startRequested)
    {
        count = 0;
        state = State::Aborted;
        startRequested = false;
    }
    if (state == State::Running)
        state = State::Aborted;
}

size_t Recorder::getCsvSize() const
{
    return header.size() + count * LINE_LENGTH;
}

size_t Recorder::readCsv(char *buffer, size_t size, size_t offset) const
{
    size_t written = 0;
    while (written < size && offset < getCsvSize())
    {
        char line[LINE_LENGTH + 16];
        const char *source = header.c_str() + offset;
        size_t length = header.size() - offset;
        if (offset >= header.size())
        {
            size_t position = offset - header.size();
            const Sample &sample = samples[position / LINE_LENGTH];
            snprintf(line, sizeof(line), LINE_FORMAT, sample.periodMicros / 1000.0, sample.angle / ANGLE_SCALE,
                     sample.angleRate / RATE_SCALE, sample.setpoint / VELOCITY_SCALE,
                     sample.velocity / VELOCITY_SCALE, sample.excitation / EXCITATION_SCALE);
            source = line + position % LINE_LENGTH;
            length = LINE_LENGTH - position % LINE_LENGTH;
        }
        if (length > size - written)
            length = size - written;
        memcpy(buffer + written, source, length);
        written += length;
        offset += length;
    }
    return written;
}
