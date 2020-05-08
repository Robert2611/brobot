#ifndef WIFI_PROTOCOL_H
#define WIFI_PROTOCOL_H

#include "Protocol.h"
#include "Arduino.h"
#include "WebServer.h"

class ProtocolWifi : public Protocol
{
public:
    ProtocolWifi();
    void begin() override;
    void update() override;
    void print(String text) override;
    void addCommand(String _name, CommandHandler_t _handler) override;

private:
    WebServer *server;
};

#endif