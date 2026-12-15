/*
  CareBot UWB anchor - one of the three boards fixed in the room.

  Board:   Makerfabs ESP32 UWB (DW1000).  Arduino IDE: board "ESP32 Dev Module".
  Library: mf_DW1000.zip from github.com/Makerfabs/Makerfabs-ESP32-UWB
           (Sketch > Include Library > Add .ZIP Library).

  Flash this to three boards, changing ANCHOR_ID (0x81, 0x82, 0x83) and, after
  calibration, ANTENNA_DELAY for each.  An anchor needs only power (USB charger or
  power bank): it answers the patient's tag by radio and talks to nothing else.
  Write the id on the board, and enter where each one hangs in config.py (UWB_ANCHORS).
*/
#include <SPI.h>
#include "DW1000Ranging.h"

// ---------------------------------------------------------------- settings
// Each board has its own pair of numbers.  Boards calibrated so far (tag at its default
// delay, 2.000 m apart):
//     id 0x81   board MAC 34:98:7a:73:97:7c   delay 16711
//     id 0x82   board MAC 34:98:7a:72:8c:80   delay 16658
//     id 0x83   board MAC c4:de:e2:b5:91:64   delay 16600  (not calibrated: its place is
//               found by "Find the anchors", which takes up a constant error)
// (They can also be given when building, without editing this file:
//  arduino-cli compile --build-property "compiler.cpp.extra_flags=-DANCHOR_ID=0x82 -DANCHOR_DELAY=16650" ...)
#ifndef ANCHOR_ID
#define ANCHOR_ID 0x81               // 0x81, 0x82 or 0x83 - a different one on each board
#endif
#ifndef ANCHOR_DELAY
#define ANCHOR_DELAY 16711           // this board's value from the uwb_calibrate sketch
#endif
const uint16_t ANTENNA_DELAY = ANCHOR_DELAY;

// ---------------------------------------------------------------- board wiring
const uint8_t PIN_SCK = 18, PIN_MISO = 19, PIN_MOSI = 23;
const uint8_t PIN_SS = 4;            // 4 on ESP32 UWB / UWB Pro; 21 on "UWB Pro with Display"
const uint8_t PIN_RST = 27, PIN_IRQ = 34;

char address[] = "00:00:5B:D5:A9:9A:E2:9C";   // first byte becomes ANCHOR_ID

// The library answers the radio chip's interrupt inside the interrupt routine itself,
// talking to the chip over SPI there.  On the ESP32 that can crash the board ("assert
// failed: xQueueSemaphoreTake"), so the interrupt only raises a flag and the chip is
// answered from loop().  (Same code in uwb_tag, where the crash was seen.)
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

void newRange() {
  Serial.print("tag ");
  Serial.print(DW1000Ranging.getDistantDevice()->getShortAddress(), HEX);
  Serial.print("  ");
  Serial.print(DW1000Ranging.getDistantDevice()->getRange(), 2);
  Serial.print(" m  ");
  Serial.print(DW1000Ranging.getDistantDevice()->getRXPower(), 0);
  Serial.println(" dBm");
}

void newBlink(DW1000Device *device) {
  Serial.print("tag found: ");
  Serial.println(device->getShortAddress(), HEX);
}

void inactiveDevice(DW1000Device *device) {
  Serial.print("tag lost: ");
  Serial.println(device->getShortAddress(), HEX);
}

void setup() {
  Serial.begin(115200);
  delay(500);
  snprintf(address, sizeof(address), "%02X:00:5B:D5:A9:9A:E2:9C", ANCHOR_ID);
  Serial.print("CareBot UWB anchor ");
  Serial.print(ANCHOR_ID, HEX);
  Serial.print(", antenna delay ");
  Serial.println(ANTENNA_DELAY);

  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI);
  DW1000Ranging.initCommunication(PIN_RST, PIN_SS, PIN_IRQ);
  takeOverRadioIrq();
  char chip[64];                           // "DECA - model: 1, ..." when the radio chip answers;
  DW1000.getPrintableDeviceIdentifier(chip); // FFFF or 0000 = wrong PIN_SS for this board
  Serial.print("DW1000 chip: ");
  Serial.println(chip);
  DW1000.setAntennaDelay(ANTENNA_DELAY);
  DW1000Ranging.attachNewRange(newRange);
  DW1000Ranging.attachBlinkDevice(newBlink);
  DW1000Ranging.attachInactiveDevice(inactiveDevice);
  // false = keep the address above (a random one would change at every power-up)
  DW1000Ranging.startAsAnchor(address, DW1000.MODE_LONGDATA_RANGE_LOWPOWER, false);
}

void loop() {
  serviceRadio();
  DW1000Ranging.loop();
}
