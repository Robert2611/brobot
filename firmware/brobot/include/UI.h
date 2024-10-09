#ifndef UI_H
#define UI_H

#include "ESPUI.h"
#include <Brobot.h>

class UI{
    public:
    void begin(Brobot* brobot);

    private:
    float selectedTurnSpeed = 1;
    float selectedVelocity = 1;
    Brobot *brobot;
    int addSlider(const char *label, ControlColor color, float value, float min, float max, uint16_t parent, std::function<void (Control *, int)> callback);
};

#endif