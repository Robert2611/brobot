#include "Protocol.h"
#ifndef WIFI_PROTOCOL_H
#define WIFI_PROTOCOL_H

#include "WiFi.h"
#include "WebServer.h"

const char *ssid = "ESP32";        // Enter SSID here
const char *password = "12345678"; //Enter Password here
IPAddress wifi_ip(192, 168, 1, 1);
IPAddress wifi_gateway(192, 168, 1, 1);
IPAddress wifi_subnet(255, 255, 255, 0);
int wifi_port = 80;

class ProtocolWifi : public Protocol
{
public:
    ProtocolWifi();
    void update() override;
    void print(String text) override;
    void addCommand(String _name, CommandHandler_t _handler) override;

private:
    WebServer *server;
};

#endif