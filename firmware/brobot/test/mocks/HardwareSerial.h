#ifndef FAKE_HARDWARE_SERIAL_H
#define FAKE_HARDWARE_SERIAL_H

class HardwareSerial
{
public:
    template <typename T> void print(T) {}
    template <typename T> void println(T) {}
    void println() {}
};

__attribute__((unused)) static HardwareSerial Serial;
#endif
