/*
  CareBot UWB calibration - finds one anchor's ANTENNA_DELAY.

  Every DW1000 board measures a little long or short (20-50 cm is normal) until
  its "antenna delay" is tuned.  Do this once per anchor board:

    1. Flash uwb_tag to the tag board (it stays at the default delay) and power it.
    2. Put this anchor board and the tag exactly KNOWN_DISTANCE_M apart, at the
       same height, in clear view of each other, away from walls and metal.
    3. Flash this sketch to the anchor board and open the serial monitor (115200).
    4. Wait for "RESULT: ANTENNA_DELAY = ....".  Write the number on the board
       and put it in uwb_anchor.ino when you flash that board as an anchor.

  It tries a delay, averages a batch of distances, and steps the delay up or
  down, halving the step each time the error changes sign.
*/
#include <SPI.h>
#include "DW1000Ranging.h"

// ---------------------------------------------------------------- settings
const float KNOWN_DISTANCE_M = 2.000;        // tape-measured, antenna to antenna
const int BATCH = 20;                        // distances averaged per try

// ---------------------------------------------------------------- board wiring
const uint8_t PIN_SCK = 18, PIN_MISO = 19, PIN_MOSI = 23;
const uint8_t PIN_SS = 4;                    // 4 on ESP32 UWB / UWB Pro; 21 on "UWB Pro with Display"
const uint8_t PIN_RST = 27, PIN_IRQ = 34;

char address[] = "8F:00:5B:D5:A9:9A:E2:9C";
uint16_t antennaDelay = 16600;               // starting guess
int stepSize = 100;
float sum = 0, lastError = 0;
int count = 0;
bool done = false;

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

float lastRaw = 0;                           // newest distance, used or not
uint32_t rejected = 0, lastNote = 0;
int skip = 0;                                // distances to drop after the delay was changed

// The library's setAntennaDelay() only stores the number; the chip gets it when the
// configuration is committed at start-up.  To change it while running, the chip's two
// antenna-delay registers have to be written as well (without this the measured
// distance does not move at all, whatever delay is tried).
void applyDelay(uint16_t value) {
  DW1000.setAntennaDelay(value);
  byte b[2] = { (byte)(value & 0xFF), (byte)(value >> 8) };
  DW1000.writeBytes(TX_ANTD, NO_SUB, b, LEN_TX_ANTD);
  DW1000.writeBytes(LDE_IF, LDE_RXANTD_SUB, b, LEN_LDE_RXANTD);
  skip = 3;                                  // exchanges that straddle the change are no good
}

void newRange() {
  float d = DW1000Ranging.getDistantDevice()->getRange();
  lastRaw = d;
  if (skip > 0) { skip--; return; }
  // far from the known distance = a failed exchange, or the boards are not that far apart
  if (d < KNOWN_DISTANCE_M - 1.5 || d > KNOWN_DISTANCE_M + 1.5) { rejected++; return; }
  sum += d;
  if (++count < (done ? 3 * BATCH : BATCH)) return;
  float mean = sum / count;
  float error = mean - KNOWN_DISTANCE_M;
  sum = 0;
  count = 0;
  Serial.print(done ? "check: delay " : "delay ");
  Serial.print(antennaDelay);
  Serial.print("  measured ");
  Serial.print(mean, 3);
  Serial.print(" m  error ");
  Serial.print(error * 100.0, 1);
  Serial.println(" cm");
  if (done) return;                          // finished: keeps showing what the board now measures
  if (stepSize < 3) {
    done = true;
    Serial.println();
    Serial.print("RESULT: ANTENNA_DELAY = ");
    Serial.println(antennaDelay);
    Serial.println("Write it on this board and set it in uwb_anchor.ino.");
    return;
  }
  if (error * lastError < 0.0) stepSize /= 2;  // crossed the right value: come back in smaller steps
  lastError = error;
  long next = (long)antennaDelay + ((error > 0.0) ? stepSize : -stepSize);   // a longer delay shortens the measured distance
  if (next < 16000 || next > 17200) {        // no DW1000 board is that far off
    done = true;
    Serial.println();
    Serial.print("STOPPED: the delay would have to be ");
    Serial.print(next);
    Serial.println(" - the two boards are not at the known distance. Measure again.");
    applyDelay(16600);
    antennaDelay = 16600;
    return;
  }
  antennaDelay = (uint16_t)next;
  applyDelay(antennaDelay);
}

void newBlink(DW1000Device *device) {
  Serial.print("tag found: ");
  Serial.println(device->getShortAddress(), HEX);
}

void inactiveDevice(DW1000Device *device) {
  Serial.println("tag lost - is it powered and in view?");
}

void setup() {
  Serial.begin(115200);
  delay(500);
  Serial.print("CareBot UWB calibration, tag expected at ");
  Serial.print(KNOWN_DISTANCE_M, 3);
  Serial.println(" m");
  SPI.begin(PIN_SCK, PIN_MISO, PIN_MOSI);
  DW1000Ranging.initCommunication(PIN_RST, PIN_SS, PIN_IRQ);
  takeOverRadioIrq();
  char chip[64];                           // "DECA - model: 1, ..." when the radio chip answers;
  DW1000.getPrintableDeviceIdentifier(chip); // FFFF or 0000 = wrong PIN_SS for this board
  Serial.print("DW1000 chip: ");
  Serial.println(chip);
  DW1000.setAntennaDelay(antennaDelay);
  DW1000Ranging.attachNewRange(newRange);
  DW1000Ranging.attachBlinkDevice(newBlink);
  DW1000Ranging.attachInactiveDevice(inactiveDevice);
  DW1000Ranging.startAsAnchor(address, DW1000.MODE_LONGDATA_RANGE_LOWPOWER, false);
}

void loop() {
  serviceRadio();
  DW1000Ranging.loop();
  if (!done && rejected >= 10 && millis() - lastNote > 3000) {   // nothing usable is coming in: say why
    lastNote = millis();
    Serial.print("ignoring readings around ");
    Serial.print(lastRaw, 2);
    Serial.print(" m: too far from the expected ");
    Serial.print(KNOWN_DISTANCE_M, 2);
    Serial.println(" m - are the two boards really that far apart?");
    rejected = 0;
  }
}
