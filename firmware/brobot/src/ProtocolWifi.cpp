#include "ProtocolWifi.h"

ProtocolWifi::ProtocolWifi() : Protocol()
{
}

void ProtocolWifi::begin()
{
    const char *password = "12345678"; //Enter Password here
    IPAddress wifi_ip(192, 168, 1, 1);
    IPAddress wifi_gateway(192, 168, 1, 1);
    IPAddress wifi_subnet(255, 255, 255, 0);
    int wifi_port = 80;

    WiFi.softAP(DeviceName, password);
    WiFi.softAPConfig(wifi_ip, wifi_gateway, wifi_subnet);
    delay(100);
    server = new WebServer(wifi_port);
    server->onNotFound([&server = server] {
        server->send(404, "text/plain", "Unknown Command URL");
    });
    server->begin();
}

void ProtocolWifi::update()
{
    server->handleClient();
}

void ProtocolWifi::addCommand(String name, CommandHandler_t handler)
{
    char format[] = "/%s/{}";
    char path[64];
    printf(path, format, name);
    server->on(path, [&handler, &server = server]() {
        handler(server->pathArg(0));
    });
}

void ProtocolWifi::print(String text)
{
    String data = "<html><body><pre>";
    data += text;
    data += "</pre></body></html>";
    server->send(200, "text/plain", data);
}
