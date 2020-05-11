#include <Arduino.h>
#include "WiFi.h"
#include <WiFiMulti.h>
#include "HTTPClient.h"

const char *ssid = "BroBot";
const char *password = "12345678";

#define PIN_VX 4
#define PIN_VY 16
#define PIN_REFERENCE 15

WiFiMulti wifiMulti;
HTTPClient http;

int state;

void setup()
{
  Serial.begin(115200);
  pinMode(PIN_VX, INPUT);
  pinMode(PIN_VY, INPUT);
  pinMode(PIN_REFERENCE, OUTPUT);
  digitalWrite(PIN_REFERENCE, HIGH);

  wifiMulti.addAP(ssid, password);
  http.setReuse(true);
}

bool httpSend(String command, float value)
{
  if (wifiMulti.run() == WL_CONNECTED)
  {
    String url = "http://192.168.1.1/" + command + "/" + String(value);
    Serial.println("sending: " + url);
    http.begin(url);
    int httpCode = http.GET();
    if (httpCode == HTTP_CODE_OK)
    {
      //Serial.println(http.getString());
      //do something with the returned value?
      http.end();
      return true;
    }
    else
    {
      Serial.printf("[HTTP] GET... failed, error: %s\n", http.errorToString(httpCode).c_str());
      http.end();
      return false;
    }
  }
  else
  {
    return false;
  }
}

void loop()
{
  if (wifiMulti.run() != WL_CONNECTED)
  {
    delay(500);
    Serial.println("Connecting...");
  }
  float vx = constrain((analogRead(PIN_VX) - 1780) / 1780.0, -1, 1);
  float vy = constrain((analogRead(PIN_VY) - 1780) / 1780.0, -1, 1);
  if (!httpSend("v_set", vx))
    return;
  delay(100);
  if (!httpSend("turn", -vy))
    return;
  delay(100);
  Serial.print(vx);
  Serial.print(",");
  Serial.println(vy);
}