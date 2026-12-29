#include "WebInterface.h"
#include <WiFi.h>
#include <ESPAsyncWebServer.h>
#include "Configuration.h"

// web/index.html, embedded by platformio.ini
extern const uint8_t pageStart[] asm("_binary_web_index_html_start");
extern const uint8_t pageEnd[] asm("_binary_web_index_html_end");

static const size_t MAX_MESSAGE_LENGTH = 255;

static WebProtocol protocol;
static const Recorder *recorder;
static AsyncWebServer server(80);
static AsyncWebSocket socket("/ws");

static void onSocketEvent(AsyncWebSocket *, AsyncWebSocketClient *client, AwsEventType type,
                          void *arg, uint8_t *data, size_t length)
{
    if (type == WS_EVT_CONNECT)
    {
        socket.cleanupClients();
        client->text(protocol.settingsJson().c_str());
    }
    else if (type == WS_EVT_DATA)
    {
        // all messages of the page are short, so there is no need to assemble frames
        const AwsFrameInfo *info = (const AwsFrameInfo *)arg;
        if (!info->final || info->index != 0 || info->len != length
            || info->opcode != WS_TEXT || length > MAX_MESSAGE_LENGTH)
            return;
        char message[MAX_MESSAGE_LENGTH + 1];
        memcpy(message, data, length);
        message[length] = 0;
        std::string answer = protocol.handleMessage(message);
        if (!answer.empty())
            client->text(answer.c_str());
    }
}

void WebInterface::begin(Brobot *brobot, DriveControl *driveControl)
{
    protocol.begin(brobot, driveControl);
    recorder = &brobot->recorder;
    if (!WiFi.softAP(WIFI_SSID, WIFI_PASSWORD, WIFI_CHANNEL))
    {
        Serial.println("Error starting the access point");
        return;
    }
    Serial.print("Web page: http://");
    Serial.println(WiFi.softAPIP().toString());

    socket.onEvent(onSocketEvent);
    server.addHandler(&socket);
    server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
        // the embedded text is terminated by an additional zero
        request->send(200, "text/html; charset=utf-8", pageStart, pageEnd - pageStart - 1);
    });
    server.on("/recording.csv", HTTP_GET, [](AsyncWebServerRequest *request) {
        if (recorder->getState() == Recorder::State::Running || recorder->getCount() == 0)
        {
            request->send(409, "text/plain", "no recording");
            return;
        }
        request->send("text/csv", recorder->getCsvSize(), [](uint8_t *buffer, size_t size, size_t offset) {
            return recorder->readCsv((char *)buffer, size, offset);
        });
    });
    server.begin();
}
