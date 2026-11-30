// Raspberry Pi Pico, Arduino-Pico core. USB serial 115200 baud.
#include <Arduino.h>
constexpr int phaseA = 2, phaseB = 3;
volatile int32_t ticks = 0;
volatile uint32_t invalid = 0;
volatile uint8_t previous;
uint8_t phases() { return (digitalRead(phaseA) << 1) | digitalRead(phaseB); }
void onEdge() {
  static constexpr int8_t step[] = {0,1,-1,0,-1,0,0,1,1,0,0,-1,0,-1,1,0};
  uint8_t now = phases();
  if ((previous ^ now) == 3) ++invalid;
  ticks += step[(previous << 2) | now];
  previous = now;
}
void setup() {
  Serial.begin(115200);
  pinMode(phaseA, INPUT);
  pinMode(phaseB, INPUT);
  previous = phases();
  attachInterrupt(digitalPinToInterrupt(phaseA), onEdge, CHANGE);
  attachInterrupt(digitalPinToInterrupt(phaseB), onEdge, CHANGE);
}
void loop() {
  if (Serial.available() && Serial.read() == 'z') {
    noInterrupts(); ticks = 0; invalid = 0; interrupts();
  }
  static unsigned long last;
  if (millis() - last < 50) return;
  last = millis();
  noInterrupts(); int32_t n = ticks; uint32_t errors = invalid; interrupts();
  Serial.printf("%lu,%ld,%.4f,%lu\n", last, (long)n, n * (360.0 / 21000.0), (unsigned long)errors);
}
