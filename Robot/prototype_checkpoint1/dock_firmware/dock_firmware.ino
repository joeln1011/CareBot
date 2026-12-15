/*
  CareBot dock station firmware (ESP32 DevKit V1, Arduino IDE / PlatformIO)

  Turns the 14-slot carousel, opens the pill gate, counts pills with the
  IR break-beam, and shows status on the ST7735 screen. The robot's Pi talks
  to it over Wi-Fi (see dock.py):

    GET  /status                         {"ok":true,"slot":3,"homed":true,"busy":false,"error":null}
    POST /home                           {"ok":true,"slot":1}
    POST /dispense {"slot":5,"expect":3} {"ok":true,"count":3}  or  {"ok":false,"count":1,"error":"jam"}
    POST /lcd {"lines":["...","..."]}    {"ok":true}

  Every request must carry the header  X-CareBot-Key: <DOCK_KEY>.

  Pins (DevKit V1 on the breadboard, wiring on column a):
    ST7735 80x160   SDA 23 · SCL 18 · RES 17 · DC 16 · CS -> GND · VCC/BLK -> 3.3 V (AMS1117)
    ULN2003         IN1 19 · IN2 21 · IN3 22 · IN4 2   (driver board VCC from the 5 V adapter)
    Gate servo      GPIO 4   (servo power from 5 V, ground shared)
    Break-beam      GPIO 5   receiver output, pulled up; LOW = beam seen, HIGH = beam broken
    Home switch     GPIO 15  to GND; pressed = slot 1 under the chute
  GPIO 2 and 15 are boot strapping pins: if uploads fail, unplug the ULN2003 IN4 wire while flashing.

  Libraries (Library Manager): ArduinoJson 7, ESP32Servo, Adafruit ST7735 and ST7789, Adafruit GFX.
*/
#include <WiFi.h>
#include <WebServer.h>
#include <ESPmDNS.h>
#include <ArduinoJson.h>
#include <ESP32Servo.h>
#include <SPI.h>
#include <Adafruit_GFX.h>
#include <Adafruit_ST7735.h>

// ---------- edit these ----------
const char* WIFI_SSID = "YOUR_WIFI";
const char* WIFI_PASS = "YOUR_PASSWORD";
const char* DOCK_KEY  = "change-me";        // same value as CAREBOT_DOCK_KEY on the Pi
const char* HOSTNAME  = "carebot-dock";     // reachable as http://carebot-dock.local

// ---------- pins ----------
const int PIN_LCD_DC = 16, PIN_LCD_RST = 17;
const int COIL[4] = {19, 21, 22, 2};
const int PIN_GATE = 4, PIN_BEAM = 5, PIN_HOME = 15;

// ---------- carousel ----------
const int SLOTS = 14;
const long STEPS_PER_REV = 4096;            // 28BYJ-48, half-step
const float GEAR_RATIO = 1.0;               // carousel turns per motor turn
const int STEP_US = 1100;                   // raise if the motor skips
const uint8_t HALF_STEP[8][4] = {{1,0,0,0},{1,1,0,0},{0,1,0,0},{0,1,1,0},
                                 {0,0,1,0},{0,0,1,1},{0,0,0,1},{1,0,0,1}};

// ---------- gate and beam ----------
const int GATE_CLOSED = 0, GATE_OPEN = 70;
const int GATE_OPEN_MS = 500, SETTLE_MS = 1500, TRIES = 3;

Adafruit_ST7735 tft(&SPI, -1, PIN_LCD_DC, PIN_LCD_RST);
Servo gate;
WebServer server(80);

long stepsPerTurn = lround(STEPS_PER_REV / GEAR_RATIO);
long stepPos = -1;                          // -1 = not homed
int phase = 0, slotNow = 0;
bool busy = false;
String lastError = "";
volatile int beamCount = 0;
volatile unsigned long lastBeamUs = 0;

void IRAM_ATTR onBeam() {                   // rising edge = beam broken by a pill
  unsigned long now = micros();
  if (now - lastBeamUs > 30000) { beamCount++; lastBeamUs = now; }
}

// ---------- screen ----------
void show(const String lines[], int n, uint16_t bar = 0xC500) {
  tft.fillScreen(0x1124);                   // dark green
  tft.fillRect(0, 0, 160, 5, bar);
  tft.setTextColor(ST77XX_WHITE);
  tft.setTextSize(1);
  for (int i = 0; i < n && i < 4; i++) { tft.setCursor(6, 12 + i * 17); tft.print(lines[i].substring(0, 25)); }
}
void show2(const String& a, const String& b, uint16_t bar = 0xC500) { String l[2] = {a, b}; show(l, 2, bar); }

// ---------- stepper ----------
void coilsOff() { for (int i = 0; i < 4; i++) digitalWrite(COIL[i], LOW); }
void stepOnce() {
  phase = (phase + 1) % 8;                  // always one direction, so gear slack doesn't add up
  for (int i = 0; i < 4; i++) digitalWrite(COIL[i], HALF_STEP[phase][i]);
  delayMicroseconds(STEP_US);
}
bool homePressed() { return digitalRead(PIN_HOME) == LOW; }

bool home() {
  show2("Homing carousel", "");
  if (homePressed()) for (long i = 0; i < stepsPerTurn / 20; i++) stepOnce();
  for (long i = 0; i < stepsPerTurn * 12 / 10; i++) {
    if (homePressed()) { stepPos = 0; slotNow = 1; coilsOff(); return true; }
    stepOnce();
    if (i % 512 == 0) yield();
  }
  coilsOff();
  stepPos = -1;
  lastError = "home switch not found";
  return false;
}

bool goToSlot(int slot) {
  if (stepPos < 0 && !home()) return false;
  long target = lround((slot - 1) * (double)stepsPerTurn / SLOTS);
  long steps = ((target - stepPos) % stepsPerTurn + stepsPerTurn) % stepsPerTurn;
  for (long i = 0; i < steps; i++) { stepOnce(); if (i % 512 == 0) yield(); }
  coilsOff();                               // the gearbox holds the carousel
  stepPos = target;
  slotNow = slot;
  return true;
}

// ---------- dispensing ----------
int dispense(int slot, int expect, String& error) {
  if (!goToSlot(slot)) { error = lastError; return 0; }
  show2("Dispensing", "Slot " + String(slot));
  beamCount = 0;
  for (int t = 0; t < TRIES && beamCount < expect; t++) {
    gate.write(GATE_OPEN);
    delay(GATE_OPEN_MS);
    gate.write(GATE_CLOSED);
    unsigned long until = millis() + SETTLE_MS;
    while (millis() < until && beamCount < expect) delay(10);
    delay(300);                             // catch any late pill
  }
  int count = beamCount;
  if (count < expect) error = count == 0 ? "slot empty or jammed" : "jam";
  else if (count > expect) error = "too many pills counted";
  return count;
}

// ---------- web ----------
bool authorized() {
  if (server.header("X-CareBot-Key") == DOCK_KEY) return true;
  server.send(401, "application/json", "{\"ok\":false,\"error\":\"bad key\"}");
  return false;
}
void reply(JsonDocument& doc, int code = 200) { String out; serializeJson(doc, out); server.send(code, "application/json", out); }

void handleStatus() {
  if (!authorized()) return;
  JsonDocument d;
  d["ok"] = true; d["slot"] = slotNow; d["homed"] = stepPos >= 0; d["busy"] = busy;
  if (lastError.length()) d["error"] = lastError; else d["error"] = nullptr;
  reply(d);
}

void handleHome() {
  if (!authorized()) return;
  JsonDocument d;
  if (busy) { d["ok"] = false; d["error"] = "busy"; reply(d, 409); return; }
  busy = true; bool ok = home(); busy = false;
  d["ok"] = ok; d["slot"] = slotNow; if (!ok) d["error"] = lastError;
  show2(ok ? "Ready" : "Home failed", ok ? "Slot 1 at chute" : lastError, ok ? 0xC500 : 0xD000);
  reply(d, ok ? 200 : 500);
}

void handleDispense() {
  if (!authorized()) return;
  JsonDocument in, d;
  if (deserializeJson(in, server.arg("plain"))) { d["ok"] = false; d["error"] = "bad json"; reply(d, 400); return; }
  int slot = in["slot"] | 0, expect = in["expect"] | 0;
  if (slot < 1 || slot > SLOTS || expect < 1 || expect > 8) { d["ok"] = false; d["error"] = "bad slot or count"; reply(d, 400); return; }
  if (busy) { d["ok"] = false; d["error"] = "busy"; reply(d, 409); return; }
  busy = true;
  String error = "";
  int count = dispense(slot, expect, error);
  busy = false;
  lastError = error;
  d["ok"] = error.length() == 0; d["count"] = count; d["slot"] = slotNow;
  if (error.length()) { d["error"] = error; show2("Problem: " + error, "Caregiver check", 0xD000); }
  else show2("Dose sent", String(count) + " pills");
  reply(d);
}

void handleLcd() {
  if (!authorized()) return;
  JsonDocument in, d;
  deserializeJson(in, server.arg("plain"));
  String lines[4]; int n = 0;
  for (JsonVariant v : in["lines"].as<JsonArray>()) { if (n < 4) lines[n++] = v.as<String>(); }
  show(lines, n);
  d["ok"] = true; reply(d);
}

void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 4; i++) pinMode(COIL[i], OUTPUT);
  coilsOff();
  pinMode(PIN_HOME, INPUT_PULLUP);
  pinMode(PIN_BEAM, INPUT_PULLUP);
  attachInterrupt(digitalPinToInterrupt(PIN_BEAM), onBeam, RISING);
  gate.attach(PIN_GATE, 500, 2400);
  gate.write(GATE_CLOSED);

  tft.initR(INITR_MINI160x80);              // 0.96" 80x160; try INITR_MINI160x80_PLUGIN if colors are inverted
  tft.setRotation(1);
  show2("CareBot dock", "Connecting Wi-Fi");

  WiFi.mode(WIFI_STA);
  WiFi.setHostname(HOSTNAME);
  WiFi.begin(WIFI_SSID, WIFI_PASS);
  while (WiFi.status() != WL_CONNECTED) { delay(300); Serial.print("."); }
  MDNS.begin(HOSTNAME);
  Serial.printf("\nDock at http://%s.local (%s)\n", HOSTNAME, WiFi.localIP().toString().c_str());

  const char* headers[] = {"X-CareBot-Key"};
  server.collectHeaders(headers, 1);
  server.on("/status", HTTP_GET, handleStatus);
  server.on("/home", HTTP_POST, handleHome);
  server.on("/dispense", HTTP_POST, handleDispense);
  server.on("/lcd", HTTP_POST, handleLcd);
  server.begin();

  if (home()) show2("CareBot dock", WiFi.localIP().toString());
  else show2("Home failed", "Check switch", 0xD000);
}

void loop() {
  server.handleClient();
  if (WiFi.status() != WL_CONNECTED) { WiFi.reconnect(); delay(1000); }
}
