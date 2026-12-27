#ifndef RECORDER_H
#define RECORDER_H

#include <string>
#include "Arduino.h"

#define RECORDER_SAMPLES 2000

// Records every sample of the controller for the analysis on the PC, see
// simulation/README.md. While recording, short known pulses are added to the
// acceleration, since the data of a robot that stands still tells nothing about it.
class Recorder
{
public:
    enum class State
    {
        Empty,
        Running,
        Done,
        // robot stopped balancing, the data until then is available
        Aborted
    };

    // Can be called from any task, false if already running.
    // description: written to the first line of the file
    bool start(const std::string &description);
    State getState() const { return startRequested ? State::Running : (State)state; }
    int getCount() const { return startRequested ? 0 : count; }

    // called by the controller for each sample, only while balancing:
    // additional acceleration in revolutions/s^2
    float getExcitation() const;
    // angle in rad and rate in rad/s as measured, velocities in revolutions/s,
    // velocity is the result of the controller for these measured values
    void add(float angle, float angleRate, float setpoint, float velocity, float excitation);
    void abort();

    // The file as CSV. Every part can be read separately, returns the number of
    // written characters. Must not be used while running.
    size_t getCsvSize() const;
    size_t readCsv(char *buffer, size_t size, size_t offset) const;

private:
    struct Sample
    {
        uint16_t periodMicros;
        int16_t angle, angleRate, setpoint, velocity, excitation;
    };
    static int16_t pack(float value, float scale);

    Sample samples[RECORDER_SAMPLES];
    std::string header;
    uint32_t lastMicros = 0;
    volatile int count = 0;
    volatile bool startRequested = false;
    volatile State state = State::Empty;
};
#endif
