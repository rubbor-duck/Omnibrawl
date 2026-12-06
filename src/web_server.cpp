#include "web_server.hpp"

#include <Arduino.h>
#include <AsyncTCP.h>
#include <ESPAsyncWebServer.h>
#include <WiFi.h>
#include <math.h>
#include <BasicLinearAlgebra.h>

extern const char INDEX_HTML[]
    asm("_binary_src_web_server_html_start");

namespace {
constexpr char AP_SSID[] = "Omni-Brawler 1";
constexpr char AP_PASSWORD[] = "123456789";
constexpr unsigned long COMMAND_TIMEOUT_MS = 500;


AsyncWebServer server(80);

// The web-server callback and loop() can run on different ESP32 CPU cores.
// This lock keeps X, Y, Z, heading validity, and timestamp together.
portMUX_TYPE joystickMutex = portMUX_INITIALIZER_UNLOCKED;

// X and Y range from -100 to 100. Z is magnetic heading from 0 to 359 degrees.
volatile int joystickX = 0;
volatile int joystickY = 0;
volatile int joystickZ = 0;
volatile bool headingValid = false;
volatile unsigned long lastJoystickUpdate = 0;

portMUX_TYPE healthMutex = portMUX_INITIALIZER_UNLOCKED;
int robotHealth = 100;
bool imuAvailable = false;

} // namespace

namespace WebServer {

int getHealth() {
  portENTER_CRITICAL(&healthMutex);
  const int health = robotHealth;
  portEXIT_CRITICAL(&healthMutex);

  return health;
}

void setHealth(int newHealth) {
  const int limitedHealth = constrain(newHealth, 0, 100);
  portENTER_CRITICAL(&healthMutex);
  robotHealth = limitedHealth;
  portEXIT_CRITICAL(&healthMutex);
}

void setIMUAvailable(bool available) {
  imuAvailable = available;
}

void applyDamage(int damage) {
  if (damage <= 0){
    return;
  }

  portENTER_CRITICAL(&healthMutex);
  robotHealth -= min(damage, robotHealth);
  portEXIT_CRITICAL(&healthMutex);

}

void begin() {
  Serial.begin(115200);

  WiFi.mode(WIFI_AP);
  WiFi.softAP(AP_SSID, AP_PASSWORD);

  Serial.println();
  Serial.println("Wi-Fi access point started.");
  Serial.print("Network name: ");
  Serial.println(AP_SSID);
  Serial.print("Controller address: http://");
  Serial.println(WiFi.softAPIP());

  server.on("/", HTTP_GET, [](AsyncWebServerRequest *request) {
    Serial.print("Webpage requested by ");
    Serial.println(request->client()->remoteIP());

    AsyncWebServerResponse *response =
        request->beginResponse(200, "text/html", INDEX_HTML);
    response->addHeader("Cache-Control", "no-store");
    request->send(response);
  });

  server.on("/imu/status", HTTP_GET, [](AsyncWebServerRequest *request) {
    AsyncWebServerResponse *response = request->beginResponse(
        200, "text/plain", String(imuAvailable ? "ready" : "unavailable"));
    response->addHeader("Cache-Control", "no-store");
    request->send(response);
  });

  server.on("/joystick", HTTP_GET, [](AsyncWebServerRequest *request) {
    if (!request->hasParam("x") || !request->hasParam("y")) {
      Serial.print("Invalid joystick request from ");
      Serial.println(request->client()->remoteIP());
      request->send(400, "text/plain", "Missing x or y value");
      return;
    }

    const int newX =
        constrain(request->getParam("x")->value().toInt(), -100, 100);
    const int newY =
        constrain(request->getParam("y")->value().toInt(), -100, 100);
    const bool newHeadingValid = request->hasParam("headingValid") &&
                                 request->getParam("headingValid")->value() == "1";
    const int newZ = newHeadingValid && request->hasParam("z")
                         ? constrain(request->getParam("z")->value().toInt(),
                                     0, 359)
                         : 0;
    bool commandChanged;

    portENTER_CRITICAL(&joystickMutex);
    commandChanged =
        newX != joystickX || newY != joystickY || newZ != joystickZ ||
        newHeadingValid != headingValid;
    joystickX = newX;
    joystickY = newY;
    joystickZ = newZ;
    headingValid = newHeadingValid;
    lastJoystickUpdate = millis();
    portEXIT_CRITICAL(&joystickMutex);

    // Heartbeats repeat the same command, so only print values that change.
    if (commandChanged) {
      if (newHeadingValid) {
        Serial.printf("Control command received: X: %d, Y: %d, heading: %d degrees\n",
                      newX, newY, newZ);
      } else {
        Serial.printf("Control command received: X: %d, Y: %d, heading unavailable\n",
                      newX, newY);
      }
    }

    request->send(204, "text/plain", "");
  });

  server.onNotFound([](AsyncWebServerRequest *request) {
    Serial.print("Unknown page requested by ");
    Serial.print(request->client()->remoteIP());
    Serial.print(": ");
    Serial.println(request->url());
    request->send(404, "text/plain", "Not found");
  });

  // Gets health value from robot and displays it on website
  server.on("/health", HTTP_GET, [](AsyncWebServerRequest *request) {
  AsyncWebServerResponse *response =
      request->beginResponse(200, "text/plain", String(getHealth()));

  response->addHeader("Cache-Control", "no-store");
  request->send(response);
});

server.on("/health/reset", HTTP_POST,
          [](AsyncWebServerRequest *request) {
  setHealth(100);
  request->send(204, "text/plain", "");
});

  server.begin();
  lastJoystickUpdate = millis();
}

void update() {
    static uint8_t previousDeviceCount = 0;
  const uint8_t deviceCount = WiFi.softAPgetStationNum();

  if (deviceCount != previousDeviceCount) {
    if (deviceCount > previousDeviceCount) {
      Serial.printf("Device connected to Wi-Fi. Connected devices: %u\n",
                    deviceCount);
    } else {
      Serial.printf("Device disconnected from Wi-Fi. Connected devices: %u\n",
                    deviceCount);
    }
    previousDeviceCount = deviceCount;
  }

  bool commandTimedOut = false;
  const unsigned long now = millis();

  portENTER_CRITICAL(&joystickMutex);
  if ((joystickX != 0 || joystickY != 0 || headingValid) &&
      now - lastJoystickUpdate > COMMAND_TIMEOUT_MS) {
    joystickX = 0;
    joystickY = 0;
    joystickZ = 0;
    headingValid = false;
    commandTimedOut = true;
  }
  portEXIT_CRITICAL(&joystickMutex);

  if (commandTimedOut) {
    Serial.println("Controller timed out; movement stopped and heading invalidated");
  }
}

ControlCommand getCommand() {
    ControlCommand snapshot;
    portENTER_CRITICAL(&joystickMutex);
    snapshot.x = joystickX;
    snapshot.y = joystickY;
    snapshot.heading = joystickZ;
    snapshot.headingValid = headingValid;
    portEXIT_CRITICAL(&joystickMutex);
    
    return snapshot;
}

} // namespace WebServer


