/*
Arduino Mega + LD2450 radar + DotStar strip

CONNECTIONS:

LD2450
5V  => 5V
GND => GND
RX  => Mega TX1 (pin 18)
TX  => Mega RX1 (pin 19)

Dotstars
5V    => 5V
GND   => GND
DATA  => 12
CLOCK => 11

STARTUP LIGHT CODE (so you can see what's wrong without a serial monitor):
  dim yellow  = booting / looking for the sensor
  green flash = sensor data found on the UART, running
  red flash   = no data from the sensor at any baud rate -> check wiring (TX/RX swapped?)
*/

#include <Arduino.h>
#include <LD2450.h>
#include <Adafruit_DotStar.h>
#include <SPI.h>

#define NUMPIXELS 240
#define DATAPIN   12
#define CLOCKPIN  11
Adafruit_DotStar strip(NUMPIXELS, DATAPIN, CLOCKPIN, DOTSTAR_BRG);

// Set to false to stop USB serial debug output
#define DEBUG_SERIAL true

LD2450 ld2450;

// The LD2450 ships at 256000 baud. The sketch is tried at each of these in turn.
const long BAUD_CANDIDATES[] = {256000, 115200, 9600};
const uint8_t NUM_BAUDS = sizeof(BAUD_CANDIDATES) / sizeof(BAUD_CANDIDATES[0]);

// Tuning
const int   MAX_RANGE_X_MM = 2000;   // +/- this many mm maps across the whole strip
const int   MAX_RANGE_Y_MM = 4000;   // distance at which the blob is largest
const int   MIN_BLOB       = 3;      // blob width (pixels) when person is at the sensor
const int   MAX_BLOB       = 40;     // blob width (pixels) at MAX_RANGE_Y_MM
const float SMOOTHING      = 0.3;    // 0..1, lower = smoother but laggier
const uint32_t LOST_TIMEOUT_MS = 500; // go back to base color this long after losing the target
const uint32_t DRAW_INTERVAL_MS = 30; // strip refresh limit (keeps the serial buffer from overflowing)

uint32_t baseColor;
uint32_t blobColor;

void fillStrip(uint32_t color) {
  for (int l = 0; l < NUMPIXELS; l++) {
    strip.setPixelColor(l, color);
  }
}

void showStatus(uint32_t color) {
  fillStrip(color);
  strip.show();
}

// Listen for the LD2450 data-frame header (AA FF 03 00) at the given baud rate.
bool sensorTalksAt(long baud) {
  Serial1.end();
  Serial1.begin(baud);

  const uint8_t header[4] = {0xAA, 0xFF, 0x03, 0x00};
  uint8_t matched = 0;
  uint32_t start = millis();

  while (millis() - start < 1500) {
    while (Serial1.available()) {
      uint8_t b = Serial1.read();
      if (b == header[matched]) {
        matched++;
        if (matched == 4) return true;
      } else {
        matched = (b == header[0]) ? 1 : 0;
      }
    }
  }
  return false;
}

void setup()
{
  if (DEBUG_SERIAL) Serial.begin(115200);

  strip.begin();
  baseColor = strip.Color(20, 20, 0);
  blobColor = strip.Color(0, 0, 255);
  showStatus(baseColor);

  pinMode(LED_BUILTIN, OUTPUT);
  digitalWrite(LED_BUILTIN, LOW);

  // Find the baud rate the sensor is actually using
  long foundBaud = 0;
  for (uint8_t i = 0; i < NUM_BAUDS; i++) {
    if (sensorTalksAt(BAUD_CANDIDATES[i])) {
      foundBaud = BAUD_CANDIDATES[i];
      break;
    }
  }

  if (foundBaud) {
    if (DEBUG_SERIAL) { Serial.print("Sensor found at baud "); Serial.println(foundBaud); }
    showStatus(strip.Color(0, 40, 0));   // green
    delay(400);
  } else {
    if (DEBUG_SERIAL) Serial.println("NO SENSOR DATA at any baud - check wiring");
    showStatus(strip.Color(60, 0, 0));   // red
    delay(1500);
    foundBaud = BAUD_CANDIDATES[0];
    Serial1.end();
    Serial1.begin(foundBaud);
  }

  // Pass 'true' so the library keeps Serial1 at the baud rate found above.
  // With 'false' it calls Serial1.begin(LD2450_SERIAL_SPEED) itself, which
  // overrides the detected rate (the installed library has it set to 9600).
  // The library only sets this short timeout when it opens the port itself,
  // so set it here: read() collects one frame and returns instead of
  // blocking for up to a second while it fills its 256-byte buffer.
  Serial1.setTimeout(10);
  ld2450.begin(Serial1, true);
  showStatus(baseColor);
}

// The sensor sends numbers in a sign-magnitude style format (bit 15 set = positive),
// so convert them into normal int16_t values.
int16_t convertWeirdNumber(int16_t input) {
  if (input & (1 << 15)) {
    return input - (1 << 15);
  }
  return input * -1;
}

void loop()
{
  static bool     tracking = false;
  static float    avgX = 0, avgY = 0;
  static uint32_t lastSeen = 0;
  static uint32_t lastDraw = 0;
  static uint32_t lastDebug = 0;

  // Must be called constantly to consume the serial stream
  const int status = ld2450.read();

  if (status > 0) {
    // Use the first target the sensor reports as valid
    for (int i = 0; i < ld2450.getSensorSupportedTargetCount(); i++) {
      const LD2450::RadarTarget t = ld2450.getTarget(i);
      if (!t.valid) continue;

      int16_t realX = -convertWeirdNumber((int16_t)t.x);
      int16_t realY =  convertWeirdNumber((int16_t)t.y);

      if (!tracking) {              // jump straight to the person, don't slide in from 0
        avgX = realX;
        avgY = realY;
        tracking = true;
      } else {
        avgX += SMOOTHING * (realX - avgX);
        avgY += SMOOTHING * (realY - avgY);
      }
      lastSeen = millis();

      if (DEBUG_SERIAL && millis() - lastDebug > 500) {
        lastDebug = millis();
        Serial.print("target "); Serial.print(i);
        Serial.print("  X="); Serial.print(realX);
        Serial.print("  Y="); Serial.println(realY);
      }
      break;
    }
  }

  if (tracking && millis() - lastSeen > LOST_TIMEOUT_MS) {
    tracking = false;
  }

  digitalWrite(LED_BUILTIN, tracking ? HIGH : LOW);

  // Redraw at a limited rate, always from a clean base color
  if (millis() - lastDraw >= DRAW_INTERVAL_MS) {
    lastDraw = millis();

    fillStrip(baseColor);

    if (tracking) {
      int clampedX = constrain((int)avgX, -MAX_RANGE_X_MM, MAX_RANGE_X_MM);
      int centerPixel = map(clampedX, -MAX_RANGE_X_MM, MAX_RANGE_X_MM, 0, NUMPIXELS - 1);

      int clampedY = constrain((int)avgY, 0, MAX_RANGE_Y_MM);
      int blobSize = map(clampedY, 0, MAX_RANGE_Y_MM, MIN_BLOB, MAX_BLOB);

      int startP = centerPixel - blobSize / 2;
      int endP   = centerPixel + blobSize / 2;

      for (int j = startP; j <= endP; j++) {
        if (j >= 0 && j < NUMPIXELS) {
          strip.setPixelColor(j, blobColor);
        }
      }
    }

    strip.show();
  }
}
