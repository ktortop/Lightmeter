// LED leg finder: on all three LED ports (J4/J5/J6) at once, repeats
// pad 2 (red) on 1 s -> pad 3 (green) on 1 s -> both on 1 s -> off 0.5 s.
// Pad 1 (square) is GND. 220 ohm on the board, so wrong guesses are safe.
const int RED[3]   = {4, 5, 8};   // pad 2 of J4, J5, J6
const int GREEN[3] = {7, 6, 9};   // pad 3 of J4, J5, J6
void set(bool r, bool g) { for (int i = 0; i < 3; i++) { digitalWrite(RED[i], r); digitalWrite(GREEN[i], g); } }
void setup() {
  Serial.begin(115200);
  for (int i = 0; i < 3; i++) { pinMode(RED[i], OUTPUT); pinMode(GREEN[i], OUTPUT); }
  Serial.println(F("LED leg finder running: pad2 -> pad3 -> both -> off"));
}
void loop() {
  set(1, 0); delay(1000);
  set(0, 1); delay(1000);
  set(1, 1); delay(1000);
  set(0, 0); delay(500);
}
