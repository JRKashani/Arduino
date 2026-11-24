#include "StageLeds.h"
#include <Arduino.h>
#include "../DEFINE.h"

namespace {
const unsigned long BLINK_ON_MS = 180UL;
const unsigned long BLINK_OFF_MS = 220UL;
const unsigned long STOP_ON_MS = 800UL;

uint8_t blinksLeft = 0;
unsigned long onMs = BLINK_ON_MS;
unsigned long phaseMs = 0;
bool lit = false;

void setLeds(bool on) {
  lit = on;
  digitalWrite(LED_WHITE_PIN, on);
  digitalWrite(LED_BUILTIN, on);
}
} // namespace

void signalStage(uint8_t stage, unsigned long now) {
  pinMode(LED_WHITE_PIN, OUTPUT);
  pinMode(LED_BUILTIN, OUTPUT);
  blinksLeft = stage == 0 ? 1 : stage;
  onMs = stage == 0 ? STOP_ON_MS : BLINK_ON_MS;
  phaseMs = now;
  setLeds(true);
}

void updateStageLeds(unsigned long now) {
  if (blinksLeft == 0) return;
  if (lit && now - phaseMs >= onMs) {
    setLeds(false);
    phaseMs = now;
    blinksLeft--;
  } else if (!lit && now - phaseMs >= BLINK_OFF_MS) {
    setLeds(true);
    phaseMs = now;
  }
}
