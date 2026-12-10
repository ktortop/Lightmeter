// Rev B shield BNO055 test (UART mode on Serial2: D16 -> BNO SCL/RX, D17 <- BNO SDA/TX).
// Same UART driver as Lightmeter_Week12.ino. Serial 115200.
// Prints chip/self-test info, then 2x per second: heading, roll (eulY), pitch (eulZ),
// linear accel X (forward), calibration (sys/gyro/accel/mag, 0-3) and a LEVEL flag.
#define BNO_REG_CHIP_ID       0x00
#define BNO_REG_SW_REV_LSB    0x04
#define BNO_REG_PAGE_ID       0x07
#define BNO_REG_EULER_H_LSB   0x1A
#define BNO_REG_LIN_ACC_X_LSB 0x28
#define BNO_REG_TEMP          0x34
#define BNO_REG_CALIB_STAT    0x35
#define BNO_REG_ST_RESULT     0x36
#define BNO_REG_SYS_STATUS    0x39
#define BNO_REG_SYS_ERR       0x3A
#define BNO_REG_OPR_MODE      0x3D
#define BNO_REG_PWR_MODE      0x3E
#define BNO_REG_SYS_TRIGGER   0x3F
#define BNO_CHIP_ID         0xA0
#define BNO_OPR_MODE_CONFIG 0x00
#define BNO_OPR_MODE_NDOF   0x0C
#define BNO_PWR_MODE_NORMAL 0x00
const float levelTolerance = 5.0f;   // same as the firmware

bool bnoReadOnce(uint8_t reg, uint8_t len, uint8_t* buf) {
  while (Serial2.available()) Serial2.read();
  Serial2.write(0xAA); Serial2.write(0x01); Serial2.write(reg); Serial2.write(len);
  unsigned long t = millis();
  while (Serial2.available() < 2) if (millis() - t > 100) return false;
  uint8_t hdr = Serial2.read(), cnt = Serial2.read();
  if (hdr != 0xBB || cnt != len) return false;
  while (Serial2.available() < len) if (millis() - t > 100) return false;
  for (int i = 0; i < len; i++) buf[i] = Serial2.read();
  return true;
}
bool bnoRead(uint8_t reg, uint8_t len, uint8_t* buf) {
  for (int a = 0; a < 3; a++) { if (bnoReadOnce(reg, len, buf)) return true; delay(2); }
  return false;
}
bool bnoWriteOnce(uint8_t reg, uint8_t val) {
  while (Serial2.available()) Serial2.read();
  Serial2.write(0xAA); Serial2.write(0x00); Serial2.write(reg); Serial2.write(0x01); Serial2.write(val);
  unsigned long t = millis();
  while (Serial2.available() < 2) if (millis() - t > 100) return false;
  uint8_t hdr = Serial2.read(), status = Serial2.read();
  return hdr == 0xEE && status == 0x01;
}
bool bnoWrite(uint8_t reg, uint8_t val) {
  for (int a = 0; a < 3; a++) { if (bnoWriteOnce(reg, val)) return true; delay(5); }
  return false;
}
bool bnoReadVector(uint8_t reg, float scale, float& x, float& y, float& z) {
  uint8_t b[6];
  if (!bnoRead(reg, 6, b)) return false;
  x = (int16_t)(b[0] | (b[1] << 8)) / scale;
  y = (int16_t)(b[2] | (b[3] << 8)) / scale;
  z = (int16_t)(b[4] | (b[5] << 8)) / scale;
  return true;
}

void setup() {
  Serial.begin(115200);
  Serial.println(F("\n=== BNO055 test (Serial2, UART mode) ==="));
  Serial2.begin(115200);
  delay(1000);   // BNO055 boot time

  uint8_t id = 0; bool found = false;
  for (int i = 0; i < 5 && !found; i++) {
    if (bnoRead(BNO_REG_CHIP_ID, 1, &id) && id == BNO_CHIP_ID) found = true; else delay(200);
  }
  if (!found) {
    Serial.print(F("NO REPLY from BNO055 (last id 0x")); Serial.print(id, HEX); Serial.println(F(")"));
    Serial.println(F("Check: IMU fitted and soldered (VIN, GND, SDA, SCL, PS1 pins), JP1 bridged,"));
    Serial.println(F("D16/D17 header joints, and that USB was unplugged/replugged after soldering."));
    while (1) {}
  }
  Serial.println(F("Chip ID 0xA0: OK"));
  uint8_t b[2];
  if (bnoRead(BNO_REG_SW_REV_LSB, 2, b)) { Serial.print(F("Firmware rev: ")); Serial.print(b[1], HEX); Serial.print('.'); Serial.println(b[0], HEX); }
  if (bnoRead(BNO_REG_ST_RESULT, 1, b)) {
    Serial.print(F("Power-on self test: 0x")); Serial.print(b[0] & 0x0F, HEX);
    Serial.println((b[0] & 0x0F) == 0x0F ? F(" (accel, mag, gyro, MCU all pass)") : F(" (FAIL: bit0 accel, bit1 mag, bit2 gyro, bit3 MCU)"));
  }

  bool ok = bnoWrite(BNO_REG_OPR_MODE, BNO_OPR_MODE_CONFIG); delay(30);
  bnoWrite(BNO_REG_PAGE_ID, 0x00); delay(10);
  ok = ok && bnoWrite(BNO_REG_PWR_MODE, BNO_PWR_MODE_NORMAL); delay(10);
  bnoWrite(BNO_REG_SYS_TRIGGER, 0x80); delay(10);   // external crystal, as in the firmware
  ok = ok && bnoWrite(BNO_REG_OPR_MODE, BNO_OPR_MODE_NDOF); delay(50);
  uint8_t mode = 0;
  ok = ok && bnoRead(BNO_REG_OPR_MODE, 1, &mode) && (mode & 0x0F) == BNO_OPR_MODE_NDOF;
  Serial.println(ok ? F("NDOF fusion mode: OK (same init as the firmware)") : F("NDOF mode FAILED (writes not acknowledged)"));
  if (bnoRead(BNO_REG_SYS_STATUS, 2, b)) {
    Serial.print(F("System status ")); Serial.print(b[0]); Serial.print(F(" (5 = fusion running), error ")); Serial.println(b[1]);
  }
  Serial.println(F("\nheading   roll   pitch  linX m/s2  calib S/G/A/M  temp  level"));
}

unsigned long lastPrint = 0; int fails = 0;
void loop() {
  if (millis() - lastPrint < 500) return;
  lastPrint = millis();
  float h, r, p, lx, ly, lz; uint8_t cal = 0, temp = 0;
  bool okE = bnoReadVector(BNO_REG_EULER_H_LSB, 16.0f, h, r, p);
  bool okL = bnoReadVector(BNO_REG_LIN_ACC_X_LSB, 100.0f, lx, ly, lz);
  bnoRead(BNO_REG_CALIB_STAT, 1, &cal); bnoRead(BNO_REG_TEMP, 1, &temp);
  if (!okE || !okL) { Serial.print(F("read failed (")); Serial.print(++fails); Serial.println(F(")")); return; }
  char line[96], hs[8], rs[8], ps[8], ls[8];
  dtostrf(h, 6, 1, hs); dtostrf(r, 6, 1, rs); dtostrf(p, 6, 1, ps); dtostrf(lx, 6, 2, ls);
  snprintf(line, sizeof(line), "%s %s %s   %s      %d/%d/%d/%d      %2dC  %s",
           hs, rs, ps, ls, (cal >> 6) & 3, (cal >> 4) & 3, (cal >> 2) & 3, cal & 3, (int8_t)temp,
           fabs(r) < levelTolerance ? "LEVEL" : "TILTED");
  Serial.println(line);
}
