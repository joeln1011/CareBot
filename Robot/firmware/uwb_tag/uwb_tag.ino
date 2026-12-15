/*
  CareBot UWB tag - the board the patient wears.

  Board:   Makerfabs ESP32 UWB (DW1000).  Arduino IDE: board "ESP32 Dev Module".
  Library: mf_DW1000.zip from github.com/Makerfabs/Makerfabs-ESP32-UWB

  It measures its distance to every anchor it can hear (up to 4), joins the
  robot's Wi-Fi and sends the distances to the robot five times a second:

      {"tag":"7D","r":{"81":2.31,"82":3.07,"83":1.88},"p":{"81":-79,...}}

  (metres; "p" = signal strength in dBm).  The robot turns them into a position
  (carebot/uwb.py).  Power it from a small power bank or LiPo.

  Serial monitor at 115200 shows each distance, so the tag also works as a
  tape-measure check without the robot.
*/
#include <SPI.h>
#include <WiFi.h>
#include <WiFiUdp.h>
#include "DW1000Ranging.h"

// ---------------------------------------------------------------- settings
const char *WIFI_NAME = "GoPiGo";            // the robot's own Wi-Fi (no password)
const char *WIFI_PASSWORD = "";
const IPAddress ROBOT(10, 10, 10, 10);       // the robot on that Wi-Fi
const uint16_t ROBOT_PORT = 8001;            // UWB_PORT in config.py
const uint32_t SEND_EVERY_MS = 200;
const uint32_t FORGET_AFTER_MS = 1000;       // a distance older than this is not sent
const uint16_t ANTENNA_DELAY = 16384;        // leave the tag at the chip's default: the anchors are calibrated against it

// ---------------------------------------------------------------- board wiring
const uint8_t PIN_SCK = 18, PIN_MISO = 19, PIN_MOSI = 23;
const uint8_t PIN_SS = 4;                    // 4 on ESP32 UWB / UWB Pro; 21 on "UWB Pro with Display"
const uint8_t PIN_RST = 27, PIN_IRQ = 34;

char address[] = "7D:00:22:EA:82:60:3B:9C";

// The library answers the radio chip's interrupt inside the interrupt routine itself,
// talking to the chip over SPI there.  On the ESP32 that crashes the board ("assert
// failed: xQueueSemaphoreTake") as soon as the interrupt lands while the system is
// busy, which with Wi-Fi on happens within a minute.  So the interrupt only raises a
// flag, and the chip is answered from loop().
volatile bool radioEvent = false;
void IRAM_ATTR onRadioIrq() { radioEvent = true; }

void takeOverRadioIrq() {                    // call right after initCommunication()
  detachInterrupt(digitalPinToInterrupt(PIN_IRQ));
  attachInterrupt(digitalPinToInterrupt(PIN_IRQ), onRadioIrq, RISING);
}

void serviceRadio() {                        // call at the top of loop()
  for (int n = 0; n < 8 && (radioEvent || digitalRead(PIN_IRQ)); n++) {
    radioEvent = false;
    DW1000.handleInterrupt();
  }
}

struct Link {
  uint16_t anchor;
  float metres;
  float dbm;
  uint32_t at;
  bool used;
};
const int MAX_LINKS = 4;                     // the library talks to at most 4 anchors
Link links[MAX_LINKS];
WiFiUDP udp;
uint32_t lastSend = 0, lastWifiTry = 0;
bool wifiWasUp = false;

void newRange() {
  DW1000Device *d = DW1000Ranging.getDistantDevice();
  uint16_t a = d->getShortAddress();
  int slot = -1;
  for (int i = 0; i < MAX_LINKS; i++) {
    if (links[i].used && links[i].anchor == a) { slot = i; break; }
    if (!links[i].used && slot < 0) slot = i;
  }
  if (slot < 0) return;
  links[slot] = { a, d->getRange(), d->getRXPower(), millis(), true };
  Serial.print("anchor ");
  Serial.print(a, HEX);
  Serial.print("  ");
  Serial.print(links[slot].metres, 2);
  Serial.print(" m  ");
  Serial.print(links[slot].dbm, 0);
  Serial.println(" dBm");
}

void newDevice(DW1000Device *device) {
  Serial.print("anchor found: ");
  Serial.println(device->getShortAddress(), HEX);
}

void inactiveDevice(DW1000Device *device) {
  uint16_t a = device->getShortAddress();
  Serial.print("anchor lost: ");
  Serial.println(a, HEX);
  for (int i = 0; i < MAX_LINKS; i++)
    if (links[i].used && links[i].anchor == a) links[i].used = false;
}

void sendToRobot() {
  uint32_t now = millis();
  String r = "", p = "";
  for (int i = 0; i < MAX_LINKS; i++) {
    if (!links[i].used || now - links[i].at > FORGET_AFTER_MS) continue;
    String id = String(links[i].anchor, HEX);
    id.toUpperCase();
    if (r.length()) { r += ","; p += ","; }
    r += "\"" + id + "\":" + String(links[i].metres, 3);
    p += "\"" + id + "\":" + String(links[i].dbm, 0);
  }
  if (!r.length()) return;                   // no anchor heard: nothing to say
  String msg = "{\"tag\":\"7D\",\"r\":{" + r + "},\"p\":{" + p + "}}";
  udp.beginPacket(ROBOT, ROBOT_PORT);
  udp.print(msg);
  udp.endPacket();
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.println("CareBot UWB tag");

  WiFi.mode(WIFI_STA);
  WiFi.setSleep(false);                      // sleeping Wi-Fi delays packets and disturbs the ranging
  WiFi.setAutoReconnect(true);
  WiFi.begin(WIFI_NAME, WIFI_PASSWORD);      // not waited for: ranging starts at once

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI);
  DW1000Ranging.initCommunication(PIN_RST, PIN_SS, PIN_IRQ);
  takeOverRadioIrq();
  char chip[64];                           // "DECA - model: 1, ..." when the radio chip answers;
  DW1000.getPrintableDeviceIdentifier(chip); // FFFF or 0000 = wrong PIN_SS for this board
  Serial.print("DW1000 chip: ");
  Serial.println(chip);
  DW1000.setAntennaDelay(ANTENNA_DELAY);
  DW1000Ranging.attachNewRange(newRange);
  DW1000Ranging.attachNewDevice(newDevice);
  DW1000Ranging.attachInactiveDevice(inactiveDevice);
  DW1000Ranging.startAsTag(address, DW1000.MODE_LONGDATA_RANGE_LOWPOWER);
}

void loop() {
  serviceRadio();
  DW1000Ranging.loop();
  uint32_t now = millis();
  bool up = WiFi.status() == WL_CONNECTED;
  if (up != wifiWasUp) {
    wifiWasUp = up;
    Serial.println(up ? "Wi-Fi: connected to the robot" : "Wi-Fi: not connected");
  }
  if (!up && now - lastWifiTry > 10000) {    // robot switched on later, or out of range for a while
    lastWifiTry = now;
    WiFi.begin(WIFI_NAME, WIFI_PASSWORD);
  }
  if (up && now - lastSend >= SEND_EVERY_MS) {
    lastSend = now;
    sendToRobot();
  }
}
