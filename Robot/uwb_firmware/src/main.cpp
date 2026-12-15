// CareBot UWB firmware (anchor, robot tag or patient tag), for the Makerfabs ESP32 UWB Pro.
//
// The ESP32 talks to the UWB module (DW1000 chip) over SPI. That is handled
// by the DW1000 library in lib/DW1000 (Makerfabs' copy of thotro/arduino-dw1000).
//
// ANCHOR:      sits on the wall and answers the tags.
// ROBOT TAG:   rides on the robot. Measures its distance to every anchor and
//              sends one line per measurement on pin IO25 (to the robot ESP32)
//              and on USB:   R,<anchor>,<metres>,<rx power dBm>   e.g.  R,2,3.41,-81.2
// PATIENT TAG: with the patient. Measures the same way and sends the same lines
//              over WiFi (UDP) to the robot, a few times a second.
// The robot's MicroPython code (robot/uwb.py) turns the distances into x, y.
#include <Arduino.h>
#include <SPI.h>
#include "DW1000Ranging.h"

#ifdef TAG_PATIENT
#include <WiFi.h>
#include <WiFiUdp.h>
#include "wifi_config.h"
WiFiUDP udp;
String pending = "";          // lines waiting to be sent
unsigned long last_send = 0;
unsigned long last_range = 0; // when the last distance came in
#endif

// Pins of the ESP32 UWB Pro (from Makerfabs' pin table)
#define SPI_SCK 18
#define SPI_MISO 19
#define SPI_MOSI 23
#define DW_CS 4      // UWB chip select
#define PIN_RST 27   // UWB reset
#define PIN_IRQ 34   // UWB interrupt

// Robot tag only: serial line out to the robot's ESP32
#define ROBOT_TX 25  // connect to the robot ESP32's D16
#define ROBOT_RX 26  // not used, but the UART needs a pin

#if !defined(ROLE_ANCHOR) && !defined(ROLE_TAG)
#error "Pick an env: anchor1, anchor2, tag_robot or tag_patient"
#endif

// Long addresses. A tag reports an anchor by its "short address", which is
// the first two bytes read backwards: "01:00:..." shows up as 1, "02:00:..." as 2.
static char address[] = "00:00:5B:D5:A9:9A:E2:9C";

void newRange()
{
    DW1000Device *d = DW1000Ranging.getDistantDevice();
    char line[48];
    snprintf(line, sizeof(line), "R,%u,%.2f,%.1f",
             d->getShortAddress(), d->getRange(), d->getRXPower());
    Serial.println(line);
#ifdef TAG_ROBOT
    Serial2.println(line);
#endif
#ifdef TAG_PATIENT
    last_range = millis();
    if (pending.length() < 600)
    {
        pending += line;
        pending += "\n";
    }
#endif
}

void newDevice(DW1000Device *d)
{
    Serial.printf("# found %u\n", d->getShortAddress());
}

void inactiveDevice(DW1000Device *d)
{
    Serial.printf("# lost %u\n", d->getShortAddress());
}

#ifdef TAG_PATIENT
bool join(const char *ssid, const char *password)
{
    Serial.printf("# joining %s\n", ssid);
    WiFi.begin(ssid, password);
    for (int i = 0; i < 30 && WiFi.status() != WL_CONNECTED; i++)
        delay(500);
    if (WiFi.status() == WL_CONNECTED)
    {
        Serial.print("# WiFi OK, my address ");
        Serial.println(WiFi.localIP());
        return true;
    }
    WiFi.disconnect();
    return false;
}

void connect_wifi()
{
    WiFi.mode(WIFI_STA);
    WiFi.setSleep(false);
    while (!join(WIFI_SSID, WIFI_PASSWORD) && !join(AP_SSID, AP_PASSWORD))
        Serial.println("# no WiFi, trying again");
}

void send_pending()
{
    // send the collected lines 4 times a second, as one packet
    if (millis() - last_send < 250 || pending.length() == 0)
        return;
    // Only send in the quiet gap after a measurement round. Sending over WiFi
    // takes a few ms, and doing it while the anchors are answering made the
    // tag miss the 2nd anchor's answer (it kept losing one of the anchors).
    unsigned long quiet = millis() - last_range;
    if (quiet < 25 || (quiet > 120 && millis() - last_send < 1000))
        return;
    last_send = millis();
    if (WiFi.status() != WL_CONNECTED)
    {
        pending = "";
        WiFi.reconnect();
        return;
    }
    IPAddress to;
    if (strlen(ROBOT_IP) == 0 || !to.fromString(ROBOT_IP))
        to = IPAddress(255, 255, 255, 255);
    udp.beginPacket(to, UDP_PORT);
    udp.print(pending);
    udp.endPacket();
    pending = "";
}
#endif

void setup()
{
    Serial.begin(115200);
    delay(500);
#if defined(TAG_ROBOT)
    Serial2.begin(115200, SERIAL_8N1, ROBOT_RX, ROBOT_TX);
    address[0] = '7'; address[1] = 'D';          // robot tag = 0x7D
    Serial.println("# CareBot UWB ROBOT TAG");
#elif defined(TAG_PATIENT)
    address[0] = '7'; address[1] = 'E';          // patient tag = 0x7E
    Serial.println("# CareBot UWB PATIENT TAG");
    connect_wifi();                              // WiFi first, then UWB
#else
    address[1] = '0' + ANCHOR_ID;                 // "01:00:..." = anchor 1
    Serial.printf("# CareBot UWB ANCHOR %d\n", ANCHOR_ID);
#endif

    SPI.begin(SPI_SCK, SPI_MISO, SPI_MOSI);
    DW1000Ranging.initCommunication(PIN_RST, DW_CS, PIN_IRQ);
    DW1000.setAntennaDelay(ANT_DELAY);
    DW1000Ranging.attachNewRange(newRange);
    DW1000Ranging.attachNewDevice(newDevice);
    DW1000Ranging.attachBlinkDevice(newDevice);
    DW1000Ranging.attachInactiveDevice(inactiveDevice);

    // Same mode on all boards (Makerfabs' tested long-range mode).
#ifdef TAG_ROBOT
    DW1000Ranging.setPollWait(0, 40);            // robot: fast, with a little random wait
    DW1000Ranging.setQuietBeforePoll(30);        // wait while the patient tag is measuring
#endif
#ifdef TAG_PATIENT
    DW1000Ranging.setPollWait(150, 80);          // patient: slower, leaves room for the robot
    DW1000Ranging.setReplySlot(12000);           // patient: more time between the anchors' answers
    DW1000Ranging.setQuietBeforePoll(40);        // wait for a gap in the robot's measuring
#endif
#ifdef ROLE_TAG
    DW1000Ranging.startAsTag(address, DW1000.MODE_LONGDATA_RANGE_LOWPOWER, false);
#else
    DW1000Ranging.startAsAnchor(address, DW1000.MODE_LONGDATA_RANGE_LOWPOWER, false);
#endif
}

void loop()
{
    DW1000Ranging.loop();
#ifdef TAG_PATIENT
    send_pending();
#endif
}
