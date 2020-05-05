#include "Arduino.h"
#define MAX_MSG_SIZE 60
typedef void (*CommandHandler_t)(const char *command, int param_c, char **param_v);

class Protocol
{
private:
    static byte msg[MAX_MSG_SIZE];
    static byte *msg_ptr;
    static CommandHandler_t onCommand;

public:
    static void update(Stream *stream);
    static void processCommand();
    static void setCommandHandler(CommandHandler_t handler);
};
