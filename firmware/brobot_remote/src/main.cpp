#define DEBUG_OLEDDISPLAY(...) Serial.printf(__VA_ARGS__)

#include <Arduino.h>
#include "ESP8266WiFi.h"
#include "ESP8266WiFiMulti.h"
#include "ESP8266HTTPClient.h"
#include "SH1106Wire.h"

#define BTN_UP 9
#define BTN_DOWN 0
#define BTN_CENTER 14
#define BTN_LEFT 12
#define BTN_RIGHT 13

SH1106Wire display(0x3C, 5, 4);

const char *ssid = "BroBot";
const char *password = "12345678";

#define PIN_VX 33
#define PIN_VY 35

#define PIN_REV_N 25
#define PIN_REV_P 26

ESP8266WiFiMulti wifiMulti;
WiFiClient client;
HTTPClient http;

float v = 0;
float v_max = 3;
float a = 1;
float rot = 0;
float v_rot = 1;

unsigned long last_update_millis;

void setup()
{
  Serial.begin(115200);
  pinMode(BTN_UP, INPUT_PULLUP);
  pinMode(BTN_DOWN, INPUT_PULLUP);
  pinMode(BTN_LEFT, INPUT_PULLUP);
  pinMode(BTN_RIGHT, INPUT_PULLUP);
  pinMode(BTN_CENTER, INPUT_PULLUP);

  wifiMulti.addAP(ssid, password);
  http.setReuse(true);

  display.init();
  display.clear();
  display.flipScreenVertically();
  display.setTextAlignment(TEXT_ALIGN_LEFT);
  display.setFont(ArialMT_Plain_16);
  display.drawString(0, 0, "Starting...");
  display.display();
}

bool httpSend(String command, float value)
{
  if (wifiMulti.run() == WL_CONNECTED)
  {
    String url = "http://192.168.1.1/" + command + "/" + String(value);
    //Serial.println("sending: " + url);
    http.begin(client, url);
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
  display.clear();

  // if (wifiMulti.run() != WL_CONNECTED)
  // {
  //   display.drawString(0, 0, "Connecting...");
  //   delay(500);
  // }
  // else
  // {
  //display.drawString(0, 0, "Connected");
  //vy *= -1.5;
  float dt = (millis() - last_update_millis) / 1000.0;
  last_update_millis = millis();

  //calculate speed setpoint
  if (digitalRead(BTN_DOWN) == LOW)
    v += a * dt;
  else if (digitalRead(BTN_UP) == LOW)
    v -= a * dt;
  //if v is too small, make it zero
  else if (abs(v) < a * dt)
    v = 0;
  //if no button is pressed, decrease the absolute value of v
  else
    v -= (v > 0 ? 1 : -1) * a * dt;
  //v = constrain(v, -v_max, v_max);

  //set rotation
  if (digitalRead(BTN_LEFT) == LOW)
    rot = -v_rot;
  else if (digitalRead(BTN_RIGHT) == LOW)
    rot = v_rot;
  else
    rot = 0;

  display.drawString(0, 32, String(v));
  display.drawString(0, 48, String(rot));
  delay(100);
  if (httpSend("v_set", v))
  {
    delay(50);
    if (httpSend("turn", rot))
    {
      delay(30);
    }
  }
  //}
  display.display();
}
