#include "SelfStart.h"
#include <Arduino.h>
#include <EEPROM.h>
#include "../DEFINE.h"

#ifndef BUILD_STAMP
#define BUILD_STAMP 0
#endif

namespace {
enum class State : uint8_t { Off, Counting, Cancelled };
State state = State::Off;
bool countStarted = false;
unsigned long countStartMs = 0;

// The EEPROM flag survives a reset: set while booting or counting down, so a
// reset that finds it set was a second press.
bool flagSet() { return EEPROM.read(SELF_START_EEPROM_ADDR) == SELF_START_FLAG; }
void setFlag(bool on) { EEPROM.update(SELF_START_EEPROM_ADDR, on ? SELF_START_FLAG : 0xFF); }

// Each build carries its time (platformio.ini). A stamp the board has not seen
// means this boot follows an upload, with the robot on the desk: no start.
bool firstBootAfterUpload() {
  uint32_t seen = 0;
  EEPROM.get(SELF_START_STAMP_ADDR, seen);
  if (seen == (uint32_t)BUILD_STAMP) return false;
  EEPROM.put(SELF_START_STAMP_ADDR, (uint32_t)BUILD_STAMP);
  return true;
}

void showLeds(bool counting, bool cancelled) {
  digitalWrite(LED_BUILTIN, counting || cancelled);
  digitalWrite(LED_RED_PIN, counting);
  digitalWrite(LED_GREEN_PIN, cancelled);
}

void endCountdown(State next) {
  state = next;
  setFlag(false);
  showLeds(false, next == State::Cancelled);
}

// Blinks faster in the last second.
void blink(unsigned long elapsed) {
  const unsigned long period = SELF_START_DELAY_MS - elapsed < 1000UL ? 125UL : 250UL;
  showLeds((elapsed / period) % 2 == 0, false);
}
} // namespace

void armSelfStart() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(LED_GREEN_PIN, OUTPUT);
  if (firstBootAfterUpload()) {
    endCountdown(State::Cancelled);
    Serial.println(F("SELFSTART off: first boot after an upload"));
    return;
  }
  if (flagSet()) {
    endCountdown(State::Cancelled);
    Serial.println(F("SELFSTART cancelled: second reset"));
    return;
  }
  setFlag(true);
  state = State::Counting;
  countStarted = false;
  showLeds(true, false);
  Serial.println(F("SELFSTART armed"));
}

void cancelSelfStart() {
  if (state != State::Counting) return;
  endCountdown(State::Off);
  Serial.println(F("SELFSTART cancelled: PC connected"));
}

// The countdown starts once setup() is done (lasers up, IMU zeroed).
bool selfStartDue(unsigned long now) {
  if (state != State::Counting) return false;
  if (!countStarted) { countStarted = true; countStartMs = now; }
  const unsigned long elapsed = now - countStartMs;
  if (elapsed < SELF_START_DELAY_MS) { blink(elapsed); return false; }
  endCountdown(State::Off);
  Serial.println(F("SELFSTART go"));
  return true;
}
