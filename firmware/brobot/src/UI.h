#ifndef UI_H
#define UI_H

#include "ESPUI.h"
#include <Brobot.h>
#include "HardwareSerial.h"

class UI{
    public:
    void begin(Brobot* brobot, HardwareSerial* serial);

    private:
    float selectedTurnSpeed = 1;
    float selectedVelocity = 1;
    Brobot *brobot;
    HardwareSerial *serial;
    int addSlider(const char *label, ControlColor color, float value, float min, float max, uint16_t parent, std::function<void (Control *, int)> callback);
};

#endif