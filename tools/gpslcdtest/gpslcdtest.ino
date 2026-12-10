// Rev B shield: LCD (J2, I2C 0x27) + GPS (Serial1, D18 -> GPS RX, D19 <- GPS TX) test. Serial 115200.
// 1. 5V rail + I2C scan (LCD should answer at 0x27; a sagging rail = cable power reversed, unplug!)
// 2. LCD: init, backlight, 4 test lines
// 3. GPS: find the baud rate (9600 default, 38400 after the firmware ran, 115200), count NMEA sentences
// 4. Every second: fix, satellites, time, lat/lon over USB and on the LCD
#include <Wire.h>
#include <LiquidCrystal_I2C.h>
#include <Adafruit_GPS.h>

LiquidCrystal_I2C lcd(0x27, 20, 4);
Adafruit_GPS GPS(&Serial1);
bool lcdOk = false;
long gpsBaud = 0;

long readVccMillivolts() {
  ADCSRB &= ~_BV(MUX5); ADMUX = _BV(REFS0) | 0x1E; delay(5);
  long sum = 0;
  for (int i = 0; i < 8; i++) { ADCSRA |= _BV(ADSC); while (ADCSRA & _BV(ADSC)) {} sum += ADC; }
  return (1100L * 1023L * 8L) / sum;
}

// Count '$' starts of plausible NMEA lines in `ms` at `baud`.
int listen(long baud, unsigned long ms, bool echo) {
  Serial1.begin(baud); delay(20);
  while (Serial1.available()) Serial1.read();
  int good = 0; char buf[90]; int n = 0; unsigned long t = millis();
  while (millis() - t < ms) {
    while (Serial1.available()) {
      char c = Serial1.read();
      if (c == '$') n = 0;
      if (n < 89) buf[n++] = c;
      if (c == '\n' && n > 6 && buf[0] == '$' && buf[1] == 'G') {
        buf[n] = 0; good++;
        if (echo && good <= 3) { Serial.print(F("    ")); Serial.print(buf); }
        n = 0;
      }
    }
  }
  return good;
}

void setup() {
  Serial.begin(115200); delay(300);
  Serial.println(F("\n=== LCD + GPS test ==="));
  long vcc = readVccMillivolts();
  Serial.print(F("5V rail: ")); Serial.print(vcc / 1000.0, 2); Serial.println(vcc < 4500 ? F(" V  LOW! Unplug and check cable power pins") : F(" V OK"));

  Wire.begin(); Wire.setWireTimeout(25000, true);
  Serial.print(F("I2C devices:")); int found = 0; bool has27 = false;
  for (byte a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { Serial.print(F(" 0x")); Serial.print(a, HEX); found++; if (a == 0x27) has27 = true; } }
  if (Wire.getWireTimeoutFlag()) Serial.print(F(" (BUS TIMEOUT: SDA/SCL stuck or swapped)"));
  Serial.println(found ? "" : " none");
  if (has27) {
    lcd.init(); lcd.backlight(); lcd.clear();
    lcd.setCursor(0, 0); lcd.print("Lightmeter rev B");
    lcd.setCursor(0, 1); lcd.print("LCD test: OK");
    lcd.setCursor(0, 2); lcd.print("GPS: searching...");
    lcdOk = true;
    Serial.println(F("LCD 0x27: OK, wrote test text (if the screen is blank or shows blocks, turn the contrast pot on the backpack)"));
  } else if (found) {
    Serial.println(F("LCD not at 0x27 but something answered: backpack may use another address (0x3F?)"));
  } else {
    Serial.println(F("LCD NOT FOUND: check cable order (board end SCL-SDA-5V-GND) and that the backlight is on"));
  }

  Serial.println(F("GPS: looking for NMEA on Serial1..."));
  const long bauds[] = {9600, 38400, 115200, 57600};
  for (int i = 0; i < 4 && !gpsBaud; i++) {
    int g = listen(bauds[i], 1500, false);
    Serial.print(F("  ")); Serial.print(bauds[i]); Serial.print(F(" baud: ")); Serial.print(g); Serial.println(F(" sentences"));
    if (g >= 2) gpsBaud = bauds[i];
  }
  if (!gpsBaud) {
    Serial.println(F("GPS: NO DATA. Check GPS header joints (VIN, GND, TX->D19, RX<-D18) and that its red FIX LED blinks"));
  } else {
    Serial.print(F("GPS talking at ")); Serial.print(gpsBaud); Serial.println(F(" baud. First sentences:"));
    listen(gpsBaud, 1200, true);
    GPS.begin(gpsBaud);
    GPS.sendCommand(PMTK_SET_NMEA_OUTPUT_RMCGGA);
    GPS.sendCommand(PMTK_SET_NMEA_UPDATE_1HZ);
    Serial.println(F("\nfix  sats  quality  time(UTC)  lat          lon          (indoors: no fix is normal)"));
  }
}

unsigned long lastPrint = 0;
void loop() {
  if (!gpsBaud) return;
  GPS.read();
  if (GPS.newNMEAreceived()) GPS.parse(GPS.lastNMEA());
  if (millis() - lastPrint < 1000) return;
  lastPrint = millis();
  char t[12]; snprintf(t, sizeof(t), "%02d:%02d:%02d", GPS.hour, GPS.minute, GPS.seconds);
  Serial.print(GPS.fix ? F(" YES ") : F(" no  ")); Serial.print(GPS.satellites); Serial.print(F("     "));
  Serial.print(GPS.fixquality); Serial.print(F("        ")); Serial.print(t); Serial.print(F("   "));
  if (GPS.fix) { Serial.print(GPS.latitudeDegrees, 6); Serial.print(F("   ")); Serial.println(GPS.longitudeDegrees, 6); }
  else Serial.println(F("-"));
  if (lcdOk) {
    lcd.setCursor(0, 2); lcd.print(GPS.fix ? "GPS: FIX  sats " : "GPS: no fix sats "); lcd.print(GPS.satellites); lcd.print("   ");
    lcd.setCursor(0, 3); lcd.print("UTC "); lcd.print(t); lcd.print("        ");
  }
}
