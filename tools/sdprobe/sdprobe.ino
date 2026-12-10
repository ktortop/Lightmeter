// Rev B shield microSD probe (no multimeter needed). Serial 115200.
// 1. D50/MISO release test: R8 pulls MISO up to U2's 3.3 V. If D50 rises after
//    being driven LOW, the 3.3 V rail (U2) and R8 are there.
// 2. D53/CS release test: R18 pulls CS up to 5 V on the Mega side.
// 3. Slow bit-banged CMD0 through U1: does the card answer at all (0x01)?
// 4. Sd2Card init at quarter speed: SD library error code says which step failed.
#include <SPI.h>
#include <SD.h>

const uint8_t MISO_P = 50, MOSI_P = 51, SCK_P = 52, CS_P = 53;

// Drive LOW, release to INPUT (no internal pull-up), read after a short wait.
// A floating line stays LOW on its own capacitance; a 10k pull-up brings it HIGH in microseconds.
int releaseTest(uint8_t pin) {
  pinMode(pin, OUTPUT); digitalWrite(pin, LOW); delay(2);
  pinMode(pin, INPUT); delayMicroseconds(300);
  int v = digitalRead(pin);
  return v;
}

uint8_t xfer(uint8_t out) {
  uint8_t in = 0;
  for (int b = 7; b >= 0; b--) {
    digitalWrite(MOSI_P, (out >> b) & 1); delayMicroseconds(20);
    digitalWrite(SCK_P, HIGH); delayMicroseconds(20);
    in = (in << 1) | digitalRead(MISO_P);
    digitalWrite(SCK_P, LOW); delayMicroseconds(20);
  }
  return in;
}

void setup() {
  Serial.begin(115200); delay(300);
  Serial.println(F("\n=== SD probe (rev B) ==="));

  pinMode(CS_P, OUTPUT); digitalWrite(CS_P, HIGH);
  int miso = releaseTest(MISO_P);
  Serial.print(F("1. D50/MISO after release (card deselected): "));
  Serial.println(miso ? F("HIGH -> R8 pull-up to 3.3 V present, so U2 is putting out ~3.3 V")
                      : F("LOW -> no 3.3 V on R8: suspect U2 joints (esp. tab/pin 2), C2, or R8 / D50 path"));

  int cs = releaseTest(CS_P);
  Serial.print(F("2. D53/CS after release: "));
  Serial.println(cs ? F("HIGH -> R18 OK") : F("LOW -> R18 missing/open, or D53 shorted"));
  pinMode(CS_P, OUTPUT); digitalWrite(CS_P, HIGH);

  pinMode(MOSI_P, OUTPUT); pinMode(SCK_P, OUTPUT); pinMode(MISO_P, INPUT);
  digitalWrite(SCK_P, LOW);
  for (int i = 0; i < 12; i++) xfer(0xFF);     // >74 clocks with CS high
  digitalWrite(CS_P, LOW); xfer(0xFF);
  const uint8_t cmd0[6] = {0x40, 0, 0, 0, 0, 0x95};
  for (int i = 0; i < 6; i++) xfer(cmd0[i]);
  Serial.print(F("3. Slow CMD0 replies:"));
  bool got = false, allFF = true, all00 = true;
  for (int i = 0; i < 10; i++) {
    uint8_t r = xfer(0xFF); Serial.print(' '); Serial.print(r, HEX);
    if (r == 0x01) got = true; if (r != 0xFF) allFF = false; if (r != 0x00) all00 = false;
  }
  digitalWrite(CS_P, HIGH); xfer(0xFF);
  Serial.println();
  if (got)        Serial.println(F("   card ANSWERED (0x01): socket, U1 and power all work"));
  else if (allFF) Serial.println(F("   all FF: card silent -> not latched in, J1 signal/VDD pins, U1 pins/output, or no 3.3 V"));
  else if (all00) Serial.println(F("   all 00: MISO held LOW -> J1 pin 7 bridged to GND, or card faulty"));
  else            Serial.println(F("   garbage: card half-answering -> marginal joint on J1 or U1, or noisy 3.3 V"));

  Sd2Card card; SdVolume vol;
  Serial.print(F("4. Sd2Card init (quarter speed): "));
  if (!card.init(SPI_QUARTER_SPEED, CS_P)) {
    Serial.print(F("FAILED, error 0x")); Serial.print(card.errorCode(), HEX);
    Serial.print(F(" data 0x")); Serial.println(card.errorData(), HEX);
    Serial.println(F("   (0x1 = no reply to CMD0, 0x8 = CMD8 voltage check, 0xA/0xC = init timeout)"));
  } else {
    Serial.print(F("OK, card type ")); Serial.println(card.type() == SD_CARD_TYPE_SDHC ? F("SDHC") : card.type() == SD_CARD_TYPE_SD2 ? F("SD2") : F("SD1"));
    Serial.print(F("   filesystem: "));
    if (vol.init(card)) { Serial.print(F("FAT")); Serial.print(vol.fatType()); Serial.println(F(" OK")); }
    else Serial.println(F("NOT FAT16/FAT32 (exFAT or NTFS?) -> reformat the card as FAT32"));
    Serial.print(F("   SD.begin at full speed: ")); Serial.println(SD.begin(CS_P) ? F("OK") : F("FAILED (works slow but not fast -> marginal signal)"));
  }
  Serial.println(F("PROBE DONE"));
}
void loop() {}
