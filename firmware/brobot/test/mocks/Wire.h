#ifndef FAKE_WIRE_H
#define FAKE_WIRE_H

struct FakeWire
{
    void begin() {}
    void setClock(unsigned long) {}
};

__attribute__((unused)) static FakeWire Wire;
#endif
