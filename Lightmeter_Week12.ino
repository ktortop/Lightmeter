// =============================================================================
// LIGHTMETER - WEEK 12
// Field-tested Nov 12 2026: IMU, GPS, TSL2591, LCD and SD card all working, with
// readings saved to the SD card and sent over USB.
//
// Based on Week 8 plus the PC-LOG changes (marked "***** PC-LOG CHANGE *****"):
// SD is optional, every logged point is also sent over USB as a "CSV," line,
// 1 Hz STATUS line, I2C bus timeout, IMU init retries, halts repeat their reason.
//
// HARDWARE: EVEI Light Meter shield rev B (see "PCB Layout/README.md")
// - microSD is a socket on the shield: own AMS1117-3.3 regulator (U2) and a
//   74LVC125A level shifter (U1). HW SPI D50/51/52, CS D53 (chipSelect below).
//   No Adafruit microSD breakout and no wire to the Mega's 3V3 pin any more.
// - GPS on Serial1 (D18/D19), BNO055 on Serial2 (D16/D17, UART mode via JP1).
// - LCD (0x27) and TSL2591 (0x29) on I2C D20/D21 through JST J2 / J3.
// - ***** REV B CHANGE ***** GPS status LED moved from D2/D3 to D4/D7, so the
//   encoder on J11 can use the interrupt pins D2 (INT4) and D3 (INT5).
// - If logging fails, run tools/sddiag (does the card answer?) and
//   tools/sdcheck (write test). tools/sddump + tools/sd_download.py copy
//   datalog.csv to the laptop over USB. shield_test/ is the board bring-up test.
// =============================================================================

#include <Wire.h>
#include <Adafruit_Sensor.h>
#include "Adafruit_TSL2591.h"
#include <Adafruit_GPS.h>
#include <SPI.h>
#include <SD.h>
#include <LiquidCrystal_I2C.h>
#include <string.h>
#include <math.h>

// ─────────────────────────────────────────────
// CONSTANTS
// ─────────────────────────────────────────────
const int   chipSelect         = 53;   // microSD CS (on-board socket, rev B shield)
const float fc_conversion      = 10.76391f;
// ***** WEEK 6 CHANGE ***** removed unused spacingThreshold constant. logTriggerDistance is
// simply a 5 ft spacing with a small margin (it was mislabeled "hysteresis").
const float logTriggerDistance = 1.60f;    // ~5.25 ft between logged points
const float levelTolerance     = 5.0f;     // degrees
const int   MIN_SATS           = 4;

// ***** PC-LOG CHANGE ***** SD is now optional. Every logged point is ALWAYS
// sent over USB as a line starting with "CSV," (run tools/pc_logger.py on the
// laptop to save them). If the SD card also works, rows go to the card too.
bool sdOk = false;
const unsigned long STATUS_PRINT_MS = 1000;   // 1 Hz "STATUS" line over USB

// LED pins
const int gps_red   = 4;   // ***** REV B CHANGE ***** was 2 (D2 is now encoder A)
const int gps_green = 7;   // ***** REV B CHANGE ***** was 3 (D3 is now encoder B)
const int lux_red   = 5;
const int lux_green = 6;
const int imu_red   = 8;
const int imu_green = 9;

// ─────────────────────────────────────────────
// BUTTONS
// Wiring (illuminated microswitch buttons): NO -> button pin below,
// COM -> GND, NC unconnected. The two side pins are the button's own light
// (5V and GND) and are separate from the switch. The pins use the Mega's
// internal pull-up, so released = HIGH and pressed = LOW.
// Each button acts once per press (on the press edge), with a 250 ms debounce.
//
// BUTTON 1 - SLEEP (D10): press to sleep, press again to wake.
//   Sleep: LCD backlight off and cleared, all three status LEDs off, and the
//   loop skips everything else (no GPS processing, IMU, light readings or
//   logging). Wake: backlight on, LCD shows "Waking up...", and normal
//   operation resumes. This is the only button that works while asleep.
//
// BUTTON 2 - LOGGING ON/OFF (D11): toggles whether readings are saved.
//   Logging starts ON at power-up. The LCD shows "Logging: ON" or
//   "Logging: OFF", and the top row of the reading screen shows LOG:ON or
//   LOG:OFF. While OFF, the device still measures and updates the LCD every
//   ~5 ft, but nothing is written to the SD card or sent over USB as a CSV row.
//
// BUTTON 3 - FORCE LOG (D12): takes one reading right now.
//   Skips the 5 ft spacing, the "must be moving" check and the fresh-GPS
//   check, so it works while standing still. It still needs: a GPS anchor
//   (before the first fix the request waits and fires once the anchor is
//   set), a good IMU read, the sensor held level, and a non-saturated light
//   reading. If logging is OFF (button 2), the forced reading is shown on the
//   LCD but not saved.
//   LCD feedback (bottom row): "FORCE LOG: TAKING..." on press, or
//   "FORCE LOG: WAIT GPS" before the first fix. Then for 2 s after the reading:
//   "FORCE LOG SAVED", "FORCED: LOG IS OFF" or "FORCE LOG: SD ERROR".
//   If the sensor is tilted, the "SENSOR NOT LEVEL" screen shows instead and
//   the forced reading waits until it is level.
// ─────────────────────────────────────────────
const int BTN_SLEEP      = 10;   // Button 1: sleep / wake
const int BTN_LOG_TOGGLE = 11;   // Button 2: logging on / off
const int BTN_FORCE_LOG  = 12;   // Button 3: force one reading now

// ***** REV B CHANGE ***** encoder port J11 (A = D2/INT4, B = D3/INT5). The shield
// has 10k pull-ups and 1k/1nF filters, so plain INPUT. Not used by this sketch yet;
// they are only set as inputs so nothing drives them.
const int ENC_A = 2;
const int ENC_B = 3;

bool isSleeping     = false;
bool loggingEnabled = true;
bool forceLog       = false;

unsigned long lastBtnSleepTime = 0;
unsigned long lastBtnLogTime   = 0;
unsigned long lastBtnForceTime = 0;
const unsigned long debounceDelay = 250;
bool prevSleepBtn = HIGH;
bool prevLogBtn   = HIGH;
bool prevForceBtn = HIGH;

// ***** WEEK 12 CHANGE ***** LCD feedback for the FORCE LOG button (button 3).
// On press, row 3 shows "FORCE LOG: TAKING..." (or "FORCE LOG: WAIT GPS" before
// the first GPS fix). When the forced reading is taken, row 3 shows the result
// for FORCE_MSG_MS, then the Lon line is put back.
const unsigned long FORCE_MSG_MS = 2000;
unsigned long forceMsgUntil = 0;   // 0 = no force-log message on screen
double        forceMsgLon   = 0;   // Lon value to restore on row 3

// GPS speed conversion
const float KNOTS_TO_MPS = 0.514444f;
const float MIN_GPS_VEL_FUSE_MPS = 0.80f;     // ignore low-speed GPS course jitter
const unsigned long GPS_FIX_FRESH_MS = 1500;  // require recent GPS anchor before logging

// ***** WEEK 6 CHANGE ***** below GPS speed we treat the device as stopped. A zero-velocity
// update is fused, and distance-triggered logging is paused, so GPS wander
// while standing still no longer creates log rows.
const float STATIONARY_SPEED_MPS = 0.30f;
const float R_ZUPT               = 0.25f;  // (m/s)^2

// GPS measurement noise
const float R_GPS_POS = 4.0f;   // m^2
const float R_GPS_VEL = 1.0f;   // (m/s)^2

// Process noise heuristics
const float Q_POS = 0.05f;
const float Q_VEL = 0.20f;

// Rate limit for repeated Serial / LCD status messages
const unsigned long STATUS_INTERVAL_MS = 1000;

unsigned long lastIMUTime        = 0;
unsigned long lastGoodGPSFixTime = 0;
unsigned long gpsSetupTime       = 0;
unsigned long lastFixTime        = 0;

float lastGpsSpeedMps = 0.0f;   // most recent RMC ground speed

// ─────────────────────────────────────────────
// SENSOR OBJECTS
// ─────────────────────────────────────────────
LiquidCrystal_I2C lcd(0x27, 20, 4);
Adafruit_TSL2591  tsl = Adafruit_TSL2591(2591);
Adafruit_GPS      GPS(&Serial1);

// ─────────────────────────────────────────────
// BNO055 UART REGISTERS
// ─────────────────────────────────────────────
#define BNO_REG_CHIP_ID       0x00
#define BNO_REG_PAGE_ID       0x07
#define BNO_REG_EULER_H_LSB   0x1A
#define BNO_REG_LIN_ACC_X_LSB 0x28
#define BNO_REG_OPR_MODE      0x3D
#define BNO_REG_PWR_MODE      0x3E
#define BNO_REG_SYS_TRIGGER   0x3F

#define BNO_CHIP_ID         0xA0
#define BNO_OPR_MODE_CONFIG 0x00
#define BNO_OPR_MODE_NDOF   0x0C
#define BNO_PWR_MODE_NORMAL 0x00

// ─────────────────────────────────────────────
// EKF STATE  [x_north, y_east, vx, vy]
// ─────────────────────────────────────────────
struct KalmanState {
  float x  = 0;
  float y  = 0;
  float vx = 0;
  float vy = 0;
};

KalmanState kf;

float P[4][4] = {
  {10,  0,  0,  0},
  { 0, 10,  0,  0},
  { 0,  0,  5,  0},
  { 0,  0,  0,  5}
};

double originLat = 0;
double originLon = 0;
bool   kfInitialized = false;

// ─────────────────────────────────────────────
// LOGGING STATE
// ─────────────────────────────────────────────
float lastLogX = 0;
float lastLogY = 0;

// ─────────────────────────────────────────────
// LED HELPER — RED / YELLOW / GREEN / OFF
// FIX: YELLOW and OFF were swapped. YELLOW = both on, OFF = both off.
// ─────────────────────────────────────────────
void setLED(int r, int g, const char* color) {
  if      (strcmp(color, "GREEN")  == 0) { digitalWrite(r, LOW);  digitalWrite(g, HIGH); }
  else if (strcmp(color, "RED")    == 0) { digitalWrite(r, HIGH); digitalWrite(g, LOW);  }
  else if (strcmp(color, "YELLOW") == 0) { digitalWrite(r, HIGH); digitalWrite(g, HIGH); }
  else                                   { digitalWrite(r, LOW);  digitalWrite(g, LOW);  }
}

// ***** PC-LOG CHANGE ***** one CSV row, printed to SD file or Serial alike
void printRow(Print& p, float fc, double lat, double lon) {
  p.print(2000 + GPS.year); p.print("-");
  print2(p, GPS.month);     p.print("-");
  print2(p, GPS.day);       p.print(",");
  print2(p, GPS.hour);      p.print(":");
  print2(p, GPS.minute);    p.print(":");
  print2(p, GPS.seconds);   p.print(",");
  p.print(fc, 2);  p.print(",");
  p.print(lat, 6); p.print(",");
  p.println(lon, 6);
}

// ***** PC-LOG CHANGE ***** halt, but keep repeating the reason over USB so
// the PC logger shows why the device stopped
void haltWithMessage(const __FlashStringHelper* msg) {
  while (1) {
    Serial.print(F("HALTED: ")); Serial.println(msg);
    delay(3000);
  }
}

float distanceMeters(float x1, float y1, float x2, float y2) {
  float dx = x2 - x1;
  float dy = y2 - y1;
  return sqrt(dx * dx + dy * dy);
}

// ***** WEEK 6 CHANGE ***** helper for zero-padded two-digit numbers (used in ISO date/time)
void print2(Print& f, int v) {
  if (v < 10) f.print("0");
  f.print(v);
}

// ─────────────────────────────────────────────
// BNO055 UART HELPERS
// FIX: error responses (0xEE xx, e.g. bus over-run) are now detected right
// away instead of stalling 100 ms waiting for bytes that never come, and
// reads/writes are retried because BNO055 UART errors are common.
// ─────────────────────────────────────────────
bool bnoReadOnce(uint8_t reg, uint8_t len, uint8_t* buf) {
  while (Serial2.available()) Serial2.read();

  Serial2.write(0xAA);
  Serial2.write(0x01);
  Serial2.write(reg);
  Serial2.write(len);

  unsigned long t = millis();
  while (Serial2.available() < 2) {
    if (millis() - t > 100) return false;
  }

  uint8_t hdr = Serial2.read();
  uint8_t cnt = Serial2.read();
  if (hdr == 0xEE) return false;               // error/status response
  if (hdr != 0xBB || cnt != len) return false;

  while (Serial2.available() < len) {
    if (millis() - t > 100) return false;
  }
  for (int i = 0; i < len; i++) buf[i] = Serial2.read();
  return true;
}

bool bnoRead(uint8_t reg, uint8_t len, uint8_t* buf) {
  for (int attempt = 0; attempt < 3; attempt++) {
    if (bnoReadOnce(reg, len, buf)) return true;
    delay(2);
  }
  return false;
}

bool bnoWriteOnce(uint8_t reg, uint8_t val) {
  while (Serial2.available()) Serial2.read();

  Serial2.write(0xAA);
  Serial2.write(0x00);
  Serial2.write(reg);
  Serial2.write(0x01);
  Serial2.write(val);

  unsigned long t = millis();
  while (Serial2.available() < 2) {
    if (millis() - t > 100) return false;
  }

  uint8_t hdr    = Serial2.read();
  uint8_t status = Serial2.read();
  return (hdr == 0xEE && status == 0x01);
}

bool bnoWrite(uint8_t reg, uint8_t val) {
  for (int attempt = 0; attempt < 3; attempt++) {
    if (bnoWriteOnce(reg, val)) return true;
    delay(5);
  }
  return false;
}

bool bnoReadVector(uint8_t reg, float scale, float& x, float& y, float& z) {
  uint8_t buf[6];
  if (!bnoRead(reg, 6, buf)) return false;

  x = (int16_t)(buf[0] | (buf[1] << 8)) / scale;
  y = (int16_t)(buf[2] | (buf[3] << 8)) / scale;
  z = (int16_t)(buf[4] | (buf[5] << 8)) / scale;
  return true;
}

// ─────────────────────────────────────────────
// IMU INIT
// FIX: write results are now checked. Previously a silently failed write
// to OPR_MODE could leave the chip in CONFIG mode, where every fusion
// register (Euler, linear accel) reads 0 while the code reports PASS.
// ─────────────────────────────────────────────
bool bnoBegin() {
  Serial2.begin(115200);
  delay(1000);

  uint8_t id = 0;
  bool found = false;
  for (int i = 0; i < 5 && !found; i++) {
    if (bnoRead(BNO_REG_CHIP_ID, 1, &id) && id == BNO_CHIP_ID) found = true;
    else delay(200);
  }
  if (!found) return false;

  if (!bnoWrite(BNO_REG_OPR_MODE, BNO_OPR_MODE_CONFIG)) return false; delay(30);
  bnoWrite(BNO_REG_PAGE_ID, 0x00);                                  delay(10);
  if (!bnoWrite(BNO_REG_PWR_MODE, BNO_PWR_MODE_NORMAL)) return false; delay(10);
  bnoWrite(BNO_REG_SYS_TRIGGER, 0x80);  /* use external crystal */  delay(10);
  if (!bnoWrite(BNO_REG_OPR_MODE, BNO_OPR_MODE_NDOF)) return false;  delay(50);

  // Confirm the mode actually changed
  uint8_t mode = 0;
  if (!bnoRead(BNO_REG_OPR_MODE, 1, &mode)) return false;
  return (mode & 0x0F) == BNO_OPR_MODE_NDOF;
}

// ─────────────────────────────────────────────
// LIGHT SENSOR CONFIG
// ─────────────────────────────────────────────
void configureSensor() {
  tsl.setGain(TSL2591_GAIN_LOW);
  tsl.setTiming(TSL2591_INTEGRATIONTIME_100MS);

  Serial.println(F("------------------------------------"));
  Serial.print(F("Gain: "));
  switch (tsl.getGain()) {
    case TSL2591_GAIN_LOW:  Serial.println(F("1x (Low)"));     break;
    case TSL2591_GAIN_MED:  Serial.println(F("25x (Medium)")); break;
    case TSL2591_GAIN_HIGH: Serial.println(F("428x (High)"));  break;
    case TSL2591_GAIN_MAX:  Serial.println(F("9876x (Max)"));  break;
  }
}

// ─────────────────────────────────────────────
// KALMAN INIT
// FIX: initial position variance was 1 m^2, tighter than the GPS itself
// (R = 4 m^2), so a bad first fix was trusted too much and corrected slowly.
// ─────────────────────────────────────────────
void initKalman(double lat, double lon) {
  originLat = lat;
  originLon = lon;

  kf.x = 0;  kf.y = 0;
  kf.vx = 0; kf.vy = 0;

  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++)
      P[i][j] = 0.0f;
  P[0][0] = R_GPS_POS;
  P[1][1] = R_GPS_POS;
  P[2][2] = 1.0f;
  P[3][3] = 1.0f;

  lastLogX = 0;
  lastLogY = 0;

  kfInitialized = true;
  lastIMUTime   = millis();

  // FIX: clear the "SEARCHING FOR ANCHOR" screen once the anchor is set
  lcd.clear();
  lcd.setCursor(0, 0); lcd.print("ANCHOR SET");
  // ***** WEEK 6 CHANGE ***** was "Move to start logging" (21 chars), which overflowed the
  // 20-column LCD and wrapped onto row 3
  lcd.setCursor(0, 1); lcd.print("Move to start log");

  Serial.println(F("KF origin set"));
}

// ─────────────────────────────────────────────
// EKF scalar update helpers
// ─────────────────────────────────────────────
float getStateByIndex(int measIndex) {
  if (measIndex == 0) return kf.x;
  if (measIndex == 1) return kf.y;
  if (measIndex == 2) return kf.vx;
  return kf.vy;
}

void kalmanUpdateScalar(int measIndex, float z, float R) {
  float hx = getStateByIndex(measIndex);
  float y = z - hx;

  float S = P[measIndex][measIndex] + R;
  if (S <= 0.0f) return;

  float K[4];
  for (int i = 0; i < 4; i++) K[i] = P[i][measIndex] / S;

  kf.x  += K[0] * y;
  kf.y  += K[1] * y;
  kf.vx += K[2] * y;
  kf.vy += K[3] * y;

  float Pold[4][4];
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++)
      Pold[i][j] = P[i][j];

  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++)
      P[i][j] = Pold[i][j] - K[i] * Pold[measIndex][j];
}

// ─────────────────────────────────────────────
// EKF PREDICT using IMU acceleration + heading
// ─────────────────────────────────────────────
void kalmanPredict(float linXForward, float headingRad) {
  if (!kfInitialized) return;

  unsigned long now = millis();
  float dt = (now - lastIMUTime) / 1000.0f;
  lastIMUTime = now;

  if (dt <= 0.0f || dt > 0.5f) return;

  float ax = linXForward * cos(headingRad);   // north
  float ay = linXForward * sin(headingRad);   // east

  // FIX: previously velocity was decayed whenever forward acceleration was
  // near zero — which is also true when walking at a steady pace, so the
  // filter kept braking itself between GPS fixes. Now we only damp when
  // GPS also says we're (nearly) stopped.
  if (fabsf(linXForward) < 0.05f) {
    ax = 0.0f;
    ay = 0.0f;
    if (lastGpsSpeedMps < MIN_GPS_VEL_FUSE_MPS) {
      kf.vx *= 0.85f;
      kf.vy *= 0.85f;
    }
  }

  kf.x  += kf.vx * dt + 0.5f * ax * dt * dt;
  kf.y  += kf.vy * dt + 0.5f * ay * dt * dt;
  kf.vx += ax * dt;
  kf.vy += ay * dt;

  float F[4][4] = {
    {1.0f, 0.0f, dt,   0.0f},
    {0.0f, 1.0f, 0.0f, dt  },
    {0.0f, 0.0f, 1.0f, 0.0f},
    {0.0f, 0.0f, 0.0f, 1.0f}
  };

  float Q[4][4] = {
    {Q_POS * dt * dt, 0, 0, 0},
    {0, Q_POS * dt * dt, 0, 0},
    {0, 0, Q_VEL * dt, 0},
    {0, 0, 0, Q_VEL * dt}
  };

  float FP[4][4];
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++) {
      FP[i][j] = 0.0f;
      for (int k = 0; k < 4; k++) FP[i][j] += F[i][k] * P[k][j];
    }

  float Pnew[4][4];
  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++) {
      Pnew[i][j] = 0.0f;
      for (int k = 0; k < 4; k++) Pnew[i][j] += FP[i][k] * F[j][k];
      Pnew[i][j] += Q[i][j];
    }

  for (int i = 0; i < 4; i++)
    for (int j = 0; j < 4; j++)
      P[i][j] = Pnew[i][j];
}

// ─────────────────────────────────────────────
// GPS UPDATES
// FIX: position used to be fused from BOTH the RMC and GGA sentence of
// each 10 Hz epoch — the same measurement twice, which made the filter
// overconfident. Now position comes from GGA only, velocity from RMC only.
// ─────────────────────────────────────────────
void kalmanUpdateGPSPosition(double lat, double lon) {
  if (!kfInitialized) {
    initKalman(lat, lon);
    lastGoodGPSFixTime = millis();
    return;
  }

  double mPerDegLat = 111111.0;
  double mPerDegLon = 111111.0 * cos(originLat * PI / 180.0);

  float zx = (float)((lat - originLat) * mPerDegLat);
  float zy = (float)((lon - originLon) * mPerDegLon);

  kalmanUpdateScalar(0, zx, R_GPS_POS);
  kalmanUpdateScalar(1, zy, R_GPS_POS);
  lastGoodGPSFixTime = millis();
}

void kalmanUpdateGPSVelocity(float speedKnots, float courseDeg) {
  float speedMps = speedKnots * KNOTS_TO_MPS;
  lastGpsSpeedMps = speedMps;

  if (!kfInitialized) return;

  // ***** WEEK 6 CHANGE ***** zero-velocity update. When GPS says we're stopped, tell the
  // filter so IMU accelerometer bias can't drift the position.
  if (speedMps < STATIONARY_SPEED_MPS) {
    kalmanUpdateScalar(2, 0.0f, R_ZUPT);
    kalmanUpdateScalar(3, 0.0f, R_ZUPT);
    return;
  }

  if (speedMps < MIN_GPS_VEL_FUSE_MPS) return;

  float courseRad = courseDeg * PI / 180.0f;
  kalmanUpdateScalar(2, speedMps * cos(courseRad), R_GPS_VEL);
  kalmanUpdateScalar(3, speedMps * sin(courseRad), R_GPS_VEL);
}

void getLatLon(double& lat, double& lon) {
  double mPerDegLat = 111111.0;
  double mPerDegLon = 111111.0 * cos(originLat * PI / 180.0);

  lat = originLat + (kf.x / mPerDegLat);
  lon = originLon + (kf.y / mPerDegLon);
}

// ─────────────────────────────────────────────
// SETUP
// ─────────────────────────────────────────────
void setup() {
  // FIX: 9600 baud was too slow for the debug output and blocked the loop
  // once the TX buffer filled. Set Serial Monitor to 115200.
  Serial.begin(115200);
  Wire.begin();
  // ***** PC-LOG CHANGE ***** without a timeout, a dead or unpowered I2C bus
  // makes lcd.init() hang forever with no message. Now it times out.
  Wire.setWireTimeout(25000, true);
  delay(1000);

  pinMode(gps_red,   OUTPUT);
  pinMode(gps_green, OUTPUT);
  pinMode(lux_red,   OUTPUT);
  pinMode(lux_green, OUTPUT);
  pinMode(imu_red,   OUTPUT);
  pinMode(imu_green, OUTPUT);
  setLED(gps_red, gps_green, "RED");
  setLED(lux_red, lux_green, "RED");
  setLED(imu_red, imu_green, "RED");

  pinMode(BTN_SLEEP,      INPUT_PULLUP);
  pinMode(BTN_LOG_TOGGLE, INPUT_PULLUP);
  pinMode(BTN_FORCE_LOG,  INPUT_PULLUP);
  pinMode(ENC_A, INPUT);   // ***** REV B CHANGE *****
  pinMode(ENC_B, INPUT);

  // ── LCD ─────────────────────────────────────────────────────────────
  Serial.println(F("LCD STARTUP"));
  lcd.init();
  lcd.backlight();
  lcd.display();
  lcd.home();

  // ── IMU ─────────────────────────────────────────────────────────────
  lcd.setCursor(0, 0); lcd.print("IMU: ");
  Serial.println(F("IMU CHECK"));
  // ***** PC-LOG CHANGE ***** the IMU init occasionally fails once right after
  // a reset (seen on the bench), then passes. Retry before halting.
  bool imuStarted = false;
  for (int attempt = 1; attempt <= 3 && !imuStarted; attempt++) {
    imuStarted = bnoBegin();
    if (!imuStarted) { Serial.print(F("IMU init attempt ")); Serial.print(attempt); Serial.println(F(" failed")); }
  }
  if (!imuStarted) {
    lcd.print("FAIL - HALTED");
    setLED(imu_red, imu_green, "RED");
    haltWithMessage(F("IMU FAIL (BNO055 on Serial2 not answering - check its power and TX2/RX2 wires)"));
  }
  Serial.println(F("IMU found"));
  lcd.print("PASS");
  setLED(imu_red, imu_green, "GREEN");

  // ── GPS ─────────────────────────────────────────────────────────────
  lcd.setCursor(0, 1); lcd.print("GPS: ");
  Serial.println(F("GPS CHECK"));
  GPS.begin(9600);
  delay(500);
  GPS.sendCommand("$PMTK251,38400*27");
  delay(500);
  GPS.begin(38400);
  GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
  GPS.sendCommand(PMTK_SET_NMEA_UPDATE_10HZ);
  GPS.sendCommand(PGCMD_ANTENNA);

  // Start background GPS reading (Timer0 compare A, ~1 kHz; Timer0
  // overflow is still used by millis(), compare A is free)

  delay(1000);
  Serial.println(F("GPS configured"));
  lcd.print("CONFIGURED");     // no real check is done here, so don't claim PASS
  setLED(gps_red, gps_green, "YELLOW");
  gpsSetupTime = millis();

  // ── Light sensor ────────────────────────────────────────────────────
  lcd.setCursor(0, 2); lcd.print("LUX: ");
  Serial.println(F("LIGHT SENSOR CHECK"));
  if (!tsl.begin()) {
    lcd.print("FAIL - HALTED");
    setLED(lux_red, lux_green, "RED");
    haltWithMessage(F("TSL2591 not found on I2C - check its power and SDA/SCL"));
  }
  Serial.println(F("TSL2591 found"));
  lcd.print("PASS");
  setLED(lux_red, lux_green, "GREEN");
  configureSensor();

  // ── SD ──────────────────────────────────────────────────────────────
  lcd.setCursor(0, 3); lcd.print("SD:  ");
  Serial.println(F("SD CHECK"));
  // ***** PC-LOG CHANGE ***** SD failure no longer halts; data goes over USB.
  sdOk = SD.begin(chipSelect);
  if (sdOk) {
    // Write a CSV header the first time the file is created
    if (!SD.exists("datalog.csv")) {
      File f = SD.open("datalog.csv", FILE_WRITE);
      // ***** WEEK 6 CHANGE ***** date column is now ISO format (yyyy-mm-dd)
      if (f) { f.println(F("date_yyyy-mm-dd,time_utc,fc,lat,lon")); f.close(); }
    }
    Serial.println(F("SD OK"));
    lcd.print("PASS");
  } else {
    Serial.println(F("SD FAIL - logging over USB only"));
    lcd.print("FAIL - USB LOG");
  }
  Serial.println(F("CSVHDR,date_yyyy-mm-dd,time_utc,fc,lat,lon"));

  delay(2500);
  lcd.clear();
  Serial.println(F("STARTING LOOP..."));
}

// ─────────────────────────────────────────────
// LOOP
// ─────────────────────────────────────────────
void loop() {
  unsigned long now = millis();

  // ── 0. Buttons (Sleep check is first so it can always wake the device) ──
  // Button 1 (D10): SLEEP / WAKE toggle. See the BUTTONS notes at the top.
  bool sleepBtn = digitalRead(BTN_SLEEP);
  if (sleepBtn == LOW && prevSleepBtn == HIGH) {
    if (now - lastBtnSleepTime > debounceDelay) {
      isSleeping = !isSleeping;
      if (isSleeping) {
        lcd.noBacklight();
        lcd.clear();
        setLED(gps_red, gps_green, "OFF");
        setLED(lux_red, lux_green, "OFF");
        setLED(imu_red, imu_green, "OFF");
        Serial.println(F("Sleep Mode: ON"));
      } else {
        lcd.backlight();
        lcd.clear();
        lcd.print("Waking up...");
        setLED(lux_red, lux_green, "GREEN");
        lastIMUTime = millis(); // Prevent huge delta-t jumps in the EKF predictor
        Serial.println(F("Sleep Mode: OFF"));
      }
      lastBtnSleepTime = now;
    }
  }
  prevSleepBtn = sleepBtn;

  // If sleeping, discard background GPS data and skip everything else
  if (isSleeping) {
    if (GPS.newNMEAreceived()) GPS.lastNMEA();   
    return;
  }

  // Button 2 (D11): LOGGING ON / OFF toggle. Readings are still measured while
  // OFF, but not saved to SD or sent over USB.
  bool logBtn = digitalRead(BTN_LOG_TOGGLE);
  if (logBtn == LOW && prevLogBtn == HIGH) {
    if (now - lastBtnLogTime > debounceDelay) {
      loggingEnabled = !loggingEnabled;
      lcd.setCursor(0, 3);
      if (loggingEnabled) lcd.print("Logging: ON         ");
      else                lcd.print("Logging: OFF        ");
      Serial.print(F("Data Logging: "));
      Serial.println(loggingEnabled ? "ON" : "OFF");
      lastBtnLogTime = now;
    }
  }
  prevLogBtn = logBtn;

  // Button 3 (D12): FORCE LOG. Sets forceLog so the logging step below takes
  // one reading immediately, without the 5 ft spacing or movement check.
  bool forceBtn = digitalRead(BTN_FORCE_LOG);
  if (forceBtn == LOW && prevForceBtn == HIGH) {
    if (now - lastBtnForceTime > debounceDelay) {
      forceLog = true;
      Serial.println(F("Force Log Requested"));
      // ***** WEEK 12 CHANGE ***** show the press on the LCD right away (20 chars each)
      lcd.setCursor(0, 3);
      lcd.print(kfInitialized ? "FORCE LOG: TAKING..." : "FORCE LOG: WAIT GPS ");
      forceMsgUntil = 0;
      lastBtnForceTime = now;
    }
  }
  prevForceBtn = forceBtn;

  // ***** WEEK 12 CHANGE ***** after the force-log result has shown for
  // FORCE_MSG_MS, put the Lon line back on row 3
  if (forceMsgUntil != 0 && (long)(now - forceMsgUntil) >= 0) {
    lcd.setCursor(0, 3); lcd.print("Lon: "); lcd.print(forceMsgLon, 5); lcd.print("     ");
    forceMsgUntil = 0;
  }

  // ── 1. Parse GPS Sentences Non-Blocking ─────────────────────────────
  if (GPS.newNMEAreceived()) {
    char* nmea = GPS.lastNMEA();
    bool isRMC = (strstr(nmea, "RMC") != NULL);
    bool isGGA = (strstr(nmea, "GGA") != NULL);

    if (GPS.parse(nmea) && GPS.fix) {
      if (isGGA) {
        lastFixTime = millis();
        if (GPS.satellites >= MIN_SATS) {
          kalmanUpdateGPSPosition(GPS.latitudeDegrees, GPS.longitudeDegrees);
        }
      } else if (isRMC) {
        kalmanUpdateGPSVelocity(GPS.speed, GPS.angle);
      }
    }
  }

  // Drain again after GPS parsing
  while (Serial1.available()) GPS.read();

  // ***** PC-LOG CHANGE ***** 1 Hz status so you can see the device is alive
  static unsigned long lastStatus = 0;
  if (now - lastStatus >= STATUS_PRINT_MS) {
    Serial.print(F("STATUS fix=")); Serial.print((int)GPS.fix);
    Serial.print(F(" sats="));      Serial.print((int)GPS.satellites);
    Serial.print(F(" anchor="));    Serial.print(kfInitialized ? 1 : 0);
    Serial.print(F(" speed_mps=")); Serial.print(lastGpsSpeedMps, 2);
    Serial.print(F(" sd="));        Serial.print(sdOk ? 1 : 0);
    Serial.print(F(" log="));       Serial.println(loggingEnabled ? 1 : 0);
    lastStatus = now;
  }

  // ── 2. Wait for first good GPS fix ──────────────────────────────────
  if (!kfInitialized) {
    static unsigned long lastSearchUpdate = 0;
    if (now - lastSearchUpdate > 1000) {
      lcd.setCursor(0, 0); lcd.print("SEARCHING FOR ANCHOR");
      lcd.setCursor(0, 1); lcd.print("Sats Found: ");
      lcd.print(GPS.satellites);
      lcd.print("   ");
      lastSearchUpdate = now;
    }
    return;
  }

  // ── 3. EKF predict using IMU ────────────────────────────────────────
  float linX, linY, linZ;
  float eulX, eulY, eulZ;

  bool imuOk = bnoReadVector(BNO_REG_LIN_ACC_X_LSB, 100.0f, linX, linY, linZ) &&
               bnoReadVector(BNO_REG_EULER_H_LSB,   16.0f,  eulX, eulY, eulZ);
  if (imuOk) {
    setLED(imu_red, imu_green, "GREEN");
    kalmanPredict(linX, eulX * PI / 180.0f);
  } else {
    setLED(imu_red, imu_green, "RED");
  }

  // ── 4. Fused lat/lon ────────────────────────────────────────────────
  double lat, lon;
  getLatLon(lat, lon);

  // ── 5. Spacing check ────────────────────────────────────────────────
  float dist = distanceMeters(lastLogX, lastLogY, kf.x, kf.y);
  bool gpsFixFresh = (millis() - lastGoodGPSFixTime) <= GPS_FIX_FRESH_MS;

  // ***** WEEK 6 CHANGE ***** distance-triggered logs require actual movement, so GPS wander
  // while standing still can't add rows. Force-log still works when stopped.
  bool moving = (lastGpsSpeedMps >= STATIONARY_SPEED_MPS);

  if ((dist >= logTriggerDistance && moving) || forceLog) {
    static unsigned long lastWaitMsg = 0;

    if (!gpsFixFresh && !forceLog) {
      // FIX: this used to print every loop pass and flood Serial
      if (millis() - lastWaitMsg >= STATUS_INTERVAL_MS) {
        Serial.println(F("Log delayed - waiting for fresh GPS anchor"));
        lastWaitMsg = millis();
      }
      return;
    }

    // ── 6. Tilt check (reuses the Euler angles read in step 3) ────────
    if (!imuOk) {
      if (millis() - lastWaitMsg >= STATUS_INTERVAL_MS) {
        Serial.println(F("IMU read failed during tilt check"));
        lastWaitMsg = millis();
      }
      return;
    }

    float rollDeg  = eulY;
    float pitchDeg = eulZ;
    bool  level    = (fabsf(rollDeg)  < levelTolerance);

    if (!level) {
      // FIX: rate-limited — clearing the LCD every pass made it flicker
      if (millis() - lastWaitMsg >= 500) {
        lcd.clear();
        lcd.setCursor(0, 0); lcd.print("SENSOR NOT LEVEL");
        lcd.setCursor(0, 1); lcd.print("Roll:  ");  lcd.print(rollDeg,  1);
        lcd.setCursor(0, 2); lcd.print("Pitch: "); lcd.print(pitchDeg, 1);
        lcd.setCursor(0, 3); lcd.print("Re-level and move");
        forceMsgUntil = 0;   // ***** WEEK 12 CHANGE ***** don't overwrite this screen with Lon
        Serial.println(F("Tilt detected - waiting for level"));
        lastWaitMsg = millis();
      }
      return;
    }

    // ── 7. Light sensor (blocks ~120 ms; GPS keeps reading via ISR) ──
    uint32_t lum  = tsl.getFullLuminosity();
    uint16_t ir   = lum >> 16;
    uint16_t full = lum & 0xFFFF;
    float    lux  = tsl.calculateLux(full, ir);

    // ***** WEEK 6 CHANGE ***** reject saturated/invalid readings instead of logging a
    // negative or zero fc. The point is retried on the next loop pass.
    if (full == 0xFFFF || ir == 0xFFFF || lux < 0) {
      if (millis() - lastWaitMsg >= STATUS_INTERVAL_MS) {
        Serial.println(F("Light sensor saturated - reading skipped"));
        lcd.setCursor(0, 1); lcd.print("FC: SATURATED       ");
        lastWaitMsg = millis();
      }
      return;
    }

    float fc = lux / fc_conversion;

    // ── 8. LCD ──────────────────────────────────────────────────────
    lcd.clear();
    lcd.setCursor(0, 0);

    float kfstdev    = sqrt(P[0][0] + P[1][1]);
    float confidence = 100.0f * (1.0f - (kfstdev / 15.24f));
    if (confidence < 0)   confidence = 0;
    if (confidence > 100) confidence = 100;

    // ***** WEEK 6 CHANGE ***** compact top row so logging ON/OFF stays visible. Previously
    // the toggle message on row 3 was overwritten by the Lon line.
    // Format: "S:12 C:100% LOG:OFF" (max 19 chars)
    lcd.print("S:");     lcd.print(GPS.satellites);
    lcd.print(" C:");    lcd.print((int)confidence); lcd.print("%");
    lcd.print(loggingEnabled ? " LOG:ON" : " LOG:OFF");

    lcd.setCursor(0, 1); lcd.print("FC: ");  lcd.print(fc, 2);
    lcd.setCursor(0, 2); lcd.print("Lat: "); lcd.print(lat, 5);
    lcd.setCursor(0, 3); lcd.print("Lon: "); lcd.print(lon, 5);

    // ── 9. CSV row ──────────────────────────────────────────────────
    bool sdWriteFailed = false;   // ***** WEEK 12 CHANGE ***** for the force-log message
    if (loggingEnabled) {
      // ***** PC-LOG CHANGE ***** always send the row over USB
      Serial.print(F("CSV,"));
      printRow(Serial, fc, lat, lon);

      if (sdOk) {
        File f = SD.open("datalog.csv", FILE_WRITE);
        if (f) {
          printRow(f, fc, lat, lon);
          f.close();
        } else {
          sdWriteFailed = true;
          Serial.println(F("ERROR: could not open datalog.csv (row was still sent over USB)"));
        }
      }

      Serial.print(F("Logged  fc="));  Serial.print(fc, 2);
      Serial.print(F("  lat="));       Serial.print(lat, 6);
      Serial.print(F("  lon="));       Serial.println(lon, 6);

      lastLogX = kf.x;
      lastLogY = kf.y;
    } else {
      // FIX: spacing wasn't advanced when logging was off, so this branch
      // re-ran (LCD clear + light read + Serial print) on every loop pass.
      Serial.println(F("Logging disabled - measurement not written"));
      lastLogX = kf.x;
      lastLogY = kf.y;
    }

    // ***** WEEK 12 CHANGE ***** if this reading came from the FORCE LOG button,
    // show the result on row 3 (20 chars each), then restore Lon after FORCE_MSG_MS
    if (forceLog) {
      lcd.setCursor(0, 3);
      if (!loggingEnabled)    lcd.print("FORCED: LOG IS OFF  ");
      else if (sdWriteFailed) lcd.print("FORCE LOG: SD ERROR ");
      else                    lcd.print("FORCE LOG SAVED     ");
      Serial.println(loggingEnabled ? F("Forced reading taken") : F("Forced reading taken (logging off, not saved)"));
      forceMsgLon   = lon;
      forceMsgUntil = millis() + FORCE_MSG_MS;
      if (forceMsgUntil == 0) forceMsgUntil = 1;   // 0 means "no message"
    }
    forceLog = false;
  }
}
