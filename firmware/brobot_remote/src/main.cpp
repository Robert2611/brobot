#include <Arduino.h>
#include "WiFi.h"
#include "HTTPClient.h"

const char *ssid = "ESP32";
const char *password = "12345678";

#define PIN_VX 35
#define PIN_VY 32
#define PIN_REFERENCE 33

void setup()
{
  Serial.begin(115200);
  pinMode(PIN_VX, INPUT);
  pinMode(PIN_VY, INPUT);
  pinMode(PIN_REFERENCE, OUTPUT);
  digitalWrite(PIN_REFERENCE, HIGH);

  WiFi.begin(ssid, password);
  while (WiFi.status() != WL_CONNECTED)
  {
    delay(500);
    Serial.println("Connecting to WiFi..");
  }

  Serial.println("Connected to the WiFi network");
}

void loop()
{

  float vx = constrain((analogRead(PIN_VX) - 1780) / 1780.0, -1, 1);
  float vy = constrain((analogRead(PIN_VY) - 1780) / 1780.0, -1, 1);
  if ((WiFi.status() == WL_CONNECTED))
  { //Check the current connection status

    HTTPClient http;
    String angle = String(vx);
    String rotation = String(-vy );
    Serial.println("sending: " + angle + ", " + rotation);
    http.begin("http://192.168.1.1/angle/" + angle + "/rotation/" + rotation); //Specify the URL
    int httpCode = http.GET();                                                 //Make the request
    if (httpCode > 0)
    {
      //Check for the returning code
      String payload = http.getString();
      //Serial.println(httpCode);
      //Serial.println(payload);
    }
    else
    {
      Serial.println("Error on HTTP request");
    }
    http.end(); //Free the resources
  }
  delay(100);
}