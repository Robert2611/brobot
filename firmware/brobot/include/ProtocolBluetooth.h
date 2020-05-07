#ifndef BLUETOOTH_PROTOCOL_H
#define BLUETOOTH_PROTOCOL_H

#define MAX_MSG_SIZE 60
#include "Protocol.h"
#include "BluetoothSerial.h"

const String BluetoothName = "BaBo";

class ProtocolBluetooth : public Protocol
{
public:
    ProtocolBluetooth();
    void update() override;
    void print(String text) override;
    void addCommand(String _name, CommandHandler_t _handler) override;

private:
    void onCommand(const char *command, int param_c, char **param_v);
    BluetoothSerial *stream;
    uint8_t msg[MAX_MSG_SIZE];
    uint8_t *msg_ptr;
    Command_t *first_command;
    void process();
};

#endif