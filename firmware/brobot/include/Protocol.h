#ifndef PROTOCOL_H
#define PROTOCOL_H
#include "WString.h"

const char DeviceName[] = "BroBot";

typedef void (*CommandHandler_t)(String paramter);

struct Command_t
{
    String name;
    CommandHandler_t handler;
    Command_t *next;
};

class Protocol
{
public:
    virtual void update() = 0;
    virtual void begin() = 0;
    virtual void print(String text) = 0;
    virtual void addCommand(String name, CommandHandler_t handler) = 0;
};

#endif