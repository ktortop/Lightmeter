// Lightmeter shield bring-up test (rev B, no sensors attached). Serial 115200.
//
// Checks, in order:
//   1. 5V rail, measured against the ATmega's internal 1.1 V bandgap (+/- ~10%).
//   2. Short scan: every shield signal pin is pulled up, then driven LOW one at a
//      time. A pin that reads LOW at rest is shorted to GND; a pin that follows
//      another pin LOW is bridged to it. Stands in for a multimeter continuity test.
//   3. SD card: SD.begin(53), list the first file, then write + read back a test
//      file (exercises MOSI/SCK/CS through U1 and MISO back, plus U2's 3.3 V).
//   4. I2C scan (expect nothing with no cables; bus timeout so a stuck bus can't hang).
//   5. LED pins: each goes HIGH for 3 s in turn, and is read back (LOW = shorted).
//   6. Live monitor of SLEEP/LOG/FORCE (D10-D12) and encoder A/B (D2/D3).
#include <SPI.h>
#include <SD.h>
#include <Wire.h>

const int SD_CS = 53;
const int LED_PINS[6] = {4, 7, 5, 6, 8, 9};
const char* LED_NAMES[6] = {"GPS red (J4)", "GPS green (J4)", "LUX red (J5)", "LUX green (J5)", "IMU red (J6)", "IMU green (J6)"};
const int BTN_PINS[3] = {10, 11, 12};
const char* BTN_NAMES[3] = {"SLEEP", "LOG", "FORCE"};
const int ENC_A = 2, ENC_B = 3;

// Pins the shield connects to something (SPI pins 50-53 left out: U1/the card drive them).
const int SCAN_PINS[] = {2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 16, 17, 18, 19, 20, 21};
const char* SCAN_NAMES[] = {"D2 ENC A", "D3 ENC B", "D4 GPS red", "D5 LUX red", "D6 LUX green", "D7 GPS green",
                            "D8 IMU red", "D9 IMU green", "D10 SLEEP", "D11 LOG", "D12 FORCE",
                            "D16 TX2->IMU", "D17 RX2<-IMU", "D18 TX1->GPS", "D19 RX1<-GPS", "D20 SDA", "D21 SCL"};
const int N_SCAN = sizeof(SCAN_PINS) / sizeof(SCAN_PINS[0]);

long readVccMillivolts() {
  // AVcc reference, measure the 1.1 V bandgap (MUX5:0 = 011110 on the 2560)
  ADCSRB &= ~_BV(MUX5);
  ADMUX = _BV(REFS0) | 0x1E;
  delay(5);
  long sum = 0;
  for (int i = 0; i < 8; i++) { ADCSRA |= _BV(ADSC); while (ADCSRA & _BV(ADSC)) {} sum += ADC; }
  return (1100L * 1023L * 8L) / sum;
}

int shortScan() {
  int problems = 0;
  for (int i = 0; i < N_SCAN; i++) pinMode(SCAN_PINS[i], INPUT_PULLUP);
  delay(200);  // let the 100 nF button caps charge through the ~35k internal pull-ups
  for (int i = 0; i < N_SCAN; i++) {
    if (digitalRead(SCAN_PINS[i]) == LOW) {
      Serial.print(F("  SHORT TO GND? ")); Serial.print(SCAN_NAMES[i]); Serial.println(F(" reads LOW with pull-up on"));
      problems++;
    }
  }
  for (int i = 0; i < N_SCAN; i++) {
    if (digitalRead(SCAN_PINS[i]) == LOW) continue;  // already reported
    pinMode(SCAN_PINS[i], OUTPUT); digitalWrite(SCAN_PINS[i], LOW);
    delayMicroseconds(200);
    for (int j = 0; j < N_SCAN; j++) {
      if (j == i) continue;
      if (digitalRead(SCAN_PINS[j]) == LOW) {
        Serial.print(F("  BRIDGE? ")); Serial.print(SCAN_NAMES[i]); Serial.print(F(" <-> ")); Serial.println(SCAN_NAMES[j]);
        problems++;
      }
    }
    pinMode(SCAN_PINS[i], INPUT_PULLUP);
    delay(30);  // recharge any debounce cap before the next pin
  }
  // A pin shorted to 5V can't be pulled LOW: drive LOW for a few microseconds and read back.
  for (int i = 0; i < N_SCAN; i++) {
    noInterrupts();
    pinMode(SCAN_PINS[i], OUTPUT); digitalWrite(SCAN_PINS[i], LOW);
    delayMicroseconds(5);
    int v = digitalRead(SCAN_PINS[i]);
    pinMode(SCAN_PINS[i], INPUT_PULLUP);
    interrupts();
    if (v == HIGH) { Serial.print(F("  SHORT TO 5V? ")); Serial.println(SCAN_NAMES[i]); problems++; }
    delay(30);
  }
  return problems;
}

void setup() {
  Serial.begin(115200); while (!Serial) {}
  Serial.println(F("\n=== Lightmeter shield test ==="));

  long vcc = readVccMillivolts();
  Serial.print(F("5V rail: ")); Serial.print(vcc / 1000.0, 2); Serial.print(F(" V "));
  Serial.println(vcc < 4500 ? F("LOW: check the power-header joints, unplug if anything is warm") :
                 vcc > 5500 ? F("HIGH?") : F("OK (USB is normally 4.6-5.1 V)"));

  Serial.println(F("Short scan (D2-D12, D16-D21):"));
  int probs = shortScan();
  Serial.println(probs ? F("  -> fix the listed joints before plugging in cables") : F("  none found"));

  pinMode(SD_CS, OUTPUT);
  Serial.print(F("SD card: "));
  if (SD.begin(SD_CS)) {
    Serial.println(F("OK (socket, level shifter U1 and 3.3 V regulator U2 all work)"));
    File root = SD.open("/"); File f = root.openNextFile();
    Serial.print(F("  first file: ")); Serial.println(f ? f.name() : "(card empty)");
    if (f) f.close(); root.close();
    SD.remove("SHLDTEST.TXT");
    File w = SD.open("SHLDTEST.TXT", FILE_WRITE);
    bool wrote = w && w.println(F("lightmeter shield write test")) > 0;
    if (w) w.close();
    File r = SD.open("SHLDTEST.TXT");
    String back = r ? r.readStringUntil('\n') : String("");
    if (r) r.close();
    SD.remove("SHLDTEST.TXT");
    Serial.println(wrote && back.startsWith(F("lightmeter shield write test")) ? F("  write/read-back: OK") : F("  write/read-back: FAILED (card read-only or MOSI path flaky)"));
  } else Serial.println(F("FAILED: no card, or check J1 pins, U1, U2, C2, C4, R7-R10, R18"));

  Wire.begin(); Wire.setWireTimeout(25000, true);
  Serial.print(F("I2C devices:")); int found = 0;
  for (byte a = 1; a < 127; a++) { Wire.beginTransmission(a); if (Wire.endTransmission() == 0) { Serial.print(F(" 0x")); Serial.print(a, HEX); found++; } }
  if (Wire.getWireTimeoutFlag()) Serial.print(F(" (BUS TIMEOUT: SDA/SCL stuck)"));
  Serial.println(found ? "" : " none (normal with no cables)");

  for (int i = 0; i < 3; i++) pinMode(BTN_PINS[i], INPUT_PULLUP);
  pinMode(ENC_A, INPUT); pinMode(ENC_B, INPUT);  // board has 10k pull-ups (R14, R15)
  for (int i = 0; i < 6; i++) { pinMode(LED_PINS[i], OUTPUT); digitalWrite(LED_PINS[i], LOW); }
  Serial.println(F("\nLED test: each LED pin goes HIGH for 3 s in turn. Then input monitor."));
}

int ledStep = 0; unsigned long lastLed = 0, lastPrint = 0;
void loop() {
  unsigned long now = millis();
  if (ledStep <= 6 && now - lastLed > 3000) {
    lastLed = now; for (int i = 0; i < 6; i++) digitalWrite(LED_PINS[i], LOW);
    if (ledStep < 6) {
      digitalWrite(LED_PINS[ledStep], HIGH); delay(2);
      Serial.print(F("LED HIGH now: ")); Serial.print(LED_NAMES[ledStep]);
      Serial.println(digitalRead(LED_PINS[ledStep]) == HIGH ? F("  (pin reads HIGH: ok)") : F("  (pin reads LOW: SHORTED)"));
    }
    else Serial.println(F("LED test done.\n"));
    ledStep++;
  }
  if (ledStep > 6 && now - lastPrint > 300) {
    lastPrint = now;
    for (int i = 0; i < 3; i++) { Serial.print(BTN_NAMES[i]); Serial.print(digitalRead(BTN_PINS[i]) == LOW ? F("=PRESSED ") : F("=up      ")); }
    Serial.print(F(" ENC A=")); Serial.print(digitalRead(ENC_A)); Serial.print(F(" B=")); Serial.println(digitalRead(ENC_B));
  }
}
