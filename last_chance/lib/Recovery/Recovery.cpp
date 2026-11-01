#include "Recovery.h"

Recovery::Recovery(const RecoveryConfig &config) : cfg(config) { reset(); }

void Recovery::reset() {
  current = RecoveryPhase::Idle;
  left = false;
  blockedActive = false;
  blockedSinceMs = 0;
  phaseStartMs = 0;
  lastEndMs = 0;
  used = 0;
}

bool Recovery::blockedConfirmed(bool blocked, unsigned long now) {
  if (!blocked) { blockedActive = false; return false; }
  if (!blockedActive) { blockedActive = true; blockedSinceMs = now; }
  return now - blockedSinceMs >= cfg.holdMs;
}

bool Recovery::begin(bool turnLeft, unsigned long now) {
  if (used > 0 && now - lastEndMs >= cfg.windowMs) used = 0;
  if (used >= cfg.maxTries) return false;
  used++;
  left = turnLeft;
  blockedActive = false;
  current = RecoveryPhase::Backing;
  phaseStartMs = now;
  return true;
}

RecoveryPhase Recovery::phase(unsigned long now) {
  if (current == RecoveryPhase::Backing && now - phaseStartMs >= cfg.backMs) {
    current = RecoveryPhase::Turning;
    phaseStartMs = now;
  } else if (current == RecoveryPhase::Turning && now - phaseStartMs >= cfg.turnMs) {
    current = RecoveryPhase::Idle;
    lastEndMs = now;
  }
  return current;
}
