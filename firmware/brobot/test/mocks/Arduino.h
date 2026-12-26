// Minimal replacement of the Arduino core for tests on the PC.
// Time only advances when a test (or a delay) advances it.
#ifndef FAKE_ARDUINO_H
#define FAKE_ARDUINO_H

#include <cmath>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <functional>
#include <string>

typedef uint8_t byte;

#define PI 3.1415926535897932384626433832795
#define IRAM_ATTR
#define HIGH 1
#define LOW 0
#define INPUT 1
#define OUTPUT 2
#define F(text) text
#define constrain(x, low, high) ((x) < (low) ? (low) : ((x) > (high) ? (high) : (x)))

struct FakeArduino
{
    // 32 bit like on the ESP32, so that overflows can be tested
    uint32_t nowMicros = 0;
    int pins[64] = {};
    std::function<void(int pin, int level)> onWrite;
};

inline FakeArduino &fakeArduino()
{
    static FakeArduino instance;
    return instance;
}

inline unsigned long micros() { return fakeArduino().nowMicros; }
inline unsigned long millis() { return fakeArduino().nowMicros / 1000; }
inline void delayMicroseconds(uint32_t us) { fakeArduino().nowMicros += us; }
inline void delay(uint32_t ms) { fakeArduino().nowMicros += ms * 1000; }
inline void pinMode(int, int) {}
inline void digitalWrite(int pin, int level)
{
    if (fakeArduino().onWrite)
        fakeArduino().onWrite(pin, level);
    fakeArduino().pins[pin] = level;
}

class String
{
public:
    String(const char *text = "") : text(text) {}
    String(int value) : text(std::to_string(value)) {}
    String(float value) : text(std::to_string(value)) {}
    long toInt() const { return atol(text.c_str()); }
    float toFloat() const { return (float)atof(text.c_str()); }

private:
    std::string text;
};

#include "HardwareSerial.h"
#endif
