#ifndef FAKE_ESPUI_H
#define FAKE_ESPUI_H

#include "Arduino.h"
#include <deque>

enum class ControlType { Tab, Pad, Slider, Min, Max };
enum class ControlColor { None, Peterriver, Carrot, Emerald };
#define COLOR_PETERRIVER ControlColor::Peterriver
#define COLOR_CARROT ControlColor::Carrot
#define COLOR_EMERALD ControlColor::Emerald

enum
{
    P_LEFT_DOWN, P_LEFT_UP, P_RIGHT_DOWN, P_RIGHT_UP,
    P_FOR_DOWN, P_FOR_UP, P_BACK_DOWN, P_BACK_UP
};

struct Control
{
    ControlType type;
    std::string label;
    String value;
    uint16_t parent;
    std::function<void(Control *, int)> callback;
};

struct FakeESPUI
{
    std::deque<Control> controls;

    uint16_t addControl(ControlType type, const char *label, const String &value,
                        ControlColor = ControlColor::None, uint16_t parent = 0,
                        std::function<void(Control *, int)> callback = nullptr)
    {
        controls.push_back({type, label, value, parent, callback});
        return controls.size();
    }
    void begin(const char *) {}

    Control *find(ControlType type, const char *label)
    {
        for (Control &control : controls)
            if (control.type == type && control.label == label)
                return &control;
        return nullptr;
    }
};

inline FakeESPUI &fakeESPUI()
{
    static FakeESPUI instance;
    return instance;
}
#define ESPUI fakeESPUI()
#endif
