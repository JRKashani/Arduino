#include "SelfStart.h"
#include <Arduino.h>
#include <EEPROM.h>
#include "../DEFINE.h"

#ifndef BUILD_STAMP
#define BUILD_STAMP 0
#endif

namespace {
enum class State : uint8_t { Off, Counting, Cancelled, Settling };
State state = State::Off;
bool countStarted = false;
unsigned long countStartMs = 0;

bool eepromFlag(int addr) { return EEPROM.read(addr) == SELF_START_FLAG; }
void setEepromFlag(int addr, bool on) { EEPROM.update(addr, on ? SELF_START_FLAG : 0xFF); }

// The countdown flag survives a reset: set while booting or counting down, so a
// reset that finds it set was a second press.
bool flagSet() { return eepromFlag(SELF_START_EEPROM_ADDR); }
void setFlag(bool on) { setEepromFlag(SELF_START_EEPROM_ADDR, on); }

// Each build carries its time (platformio.ini). A new stamp means an upload, and
// the uploader resets the board more than once, so it stays off until one boot
// has run SELF_START_SETTLE_MS without a reset.
bool uploadSettled() {
  uint32_t seen = 0;
  EEPROM.get(SELF_START_STAMP_ADDR, seen);
  if (seen != (uint32_t)BUILD_STAMP) {
    EEPROM.put(SELF_START_STAMP_ADDR, (uint32_t)BUILD_STAMP);
    setEepromFlag(SELF_START_READY_ADDR, false);
  }
  return eepromFlag(SELF_START_READY_ADDR);
}

void showLeds(bool counting, bool cancelled) {
  digitalWrite(LED_BUILTIN, counting || cancelled);
  digitalWrite(LED_RED_PIN, counting);
  digitalWrite(LED_GREEN_PIN, cancelled);
}

void endCountdown(State next) {
  state = next;
  setFlag(false);
  showLeds(false, next == State::Cancelled || next == State::Settling);
}

// Blinks faster in the last second.
void blink(unsigned long elapsed) {
  const unsigned long period = SELF_START_DELAY_MS - elapsed < 1000UL ? 125UL : 250UL;
  showLeds((elapsed / period) % 2 == 0, false);
}

void settle(unsigned long now) {
  if (now < SELF_START_SETTLE_MS) return;
  setEepromFlag(SELF_START_READY_ADDR, true);
  state = State::Off;
  showLeds(false, false);
  Serial.println(F("SELFSTART ready: the next reset starts the course"));
}
} // namespace

void armSelfStart() {
  pinMode(LED_BUILTIN, OUTPUT);
  pinMode(LED_RED_PIN, OUTPUT);
  pinMode(LED_GREEN_PIN, OUTPUT);
  if (!uploadSettled()) {
    endCountdown(State::Settling);
    Serial.println(F("SELFSTART off: just uploaded"));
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
  if (state == State::Settling) settle(now);
  if (state != State::Counting) return false;
  if (!countStarted) { countStarted = true; countStartMs = now; }
  const unsigned long elapsed = now - countStartMs;
  if (elapsed < SELF_START_DELAY_MS) { blink(elapsed); return false; }
  endCountdown(State::Off);
  Serial.println(F("SELFSTART go"));
  return true;
}
