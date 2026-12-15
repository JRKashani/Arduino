#include "StageManager.h"
#include "CourseScript.h"
#include "EntryStages.h"
#include "FunnelHeading.h"
#include "LightRef.h"
#include "LightStage.h"
#include "MotionCapsule.h"
#include "SensorsCapsule.h"
#include "StageSensors.h"
#include "WadiStage.h"
#include "WallStage.h"
#include <Recovery.h>

// Runs the course script: each stage file plays its part and names the stage
// that follows. This file owns the hand-overs, the front stop and the recovery.
namespace {
Stage current = STAGE_NONE;
bool emergencyLatched = false;
Recovery recovery({RECOVERY_HOLD_MS, RECOVERY_BACK_MS, RECOVERY_TURN_MS,
                   RECOVERY_WINDOW_MS, RECOVERY_MAX_TRIES});

const __FlashStringHelper *stageName(uint8_t stage) {
  switch (stage) {
    case STAGE_OPEN: return F("straight to the funnel");
    case STAGE_FUNNEL: return F("through the funnel");
    case STAGE_WALL: return F("right wall to the wadi");
    case STAGE_WADI: return F("across the wadi on roll");
    case STAGE_LIGHT: return F("straight at the light");
  }
  return F("none");
}

// Each stage gets its own recovery tries: the funnel's used up Stage 3's.
void beginStage(uint8_t next, unsigned long now, bool atWallEnd) {
  current = static_cast<Stage>(next);
  recovery.reset();
  if (current == STAGE_WALL) resetLightRef(); // room light measured from here on
  if (current >= STAGE_WALL) setStageSensorLogging(false);
  switch (current) {
    case STAGE_OPEN: startApproach(now); break;
    case STAGE_FUNNEL: startFunnel(now); break;
    case STAGE_WALL: startWall(now); break;
    case STAGE_WADI: startWadi(now, atWallEnd); break;
    case STAGE_LIGHT: startLight(now); break;
    default: break;
  }
  Serial.print(F("STAGE ")); Serial.print(next); Serial.print(F(": "));
  Serial.println(stageName(next));
}

uint8_t runCurrent(const SensorData &d, unsigned long now) {
  switch (current) {
    case STAGE_OPEN: return runApproach(d, now);
    case STAGE_FUNNEL: return runFunnel(d, now);
    case STAGE_WALL: return runWall(d, now);
    case STAGE_WADI: return runWadi(now) ? STAGE_WADI : STAGE_LIGHT;
    case STAGE_LIGHT: return runLight(d, now) ? STAGE_LIGHT : STAGE_NONE;
    default: return STAGE_NONE;
  }
}

bool recoverable() { return current == STAGE_FUNNEL || current == STAGE_WALL; }

// Stage 1 ends on its own front distance and Stage 2 recovers from it; Stage 5 stops on it.
bool frontBlocked(const SensorData &d) {
  if (current == STAGE_OPEN || current == STAGE_LIGHT || !d.frontValid) return false;
  if (current == STAGE_FUNNEL) return frontNearCm(d) <= FUNNEL_FRONT_STOP_CM;
  return d.frontCm <= FRONT_EMERGENCY_STOP_CM;
}

// Left close turns right. Otherwise left in Stage 3, where the wall is on the
// right. In the funnel away from the side it was closing on, else more room.
bool recoverLeft(const SensorData &d, bool diagBlocked, bool leftBlocked) {
  if (leftBlocked) return false;
  if (diagBlocked || current == STAGE_WALL) return true;
  if (funnelRateCmS() <= -FUNNEL_RECOVERY_RATE_CMS) return false;
  if (funnelRateCmS() >= FUNNEL_RECOVERY_RATE_CMS) return true;
  return cappedSideCm(d.leftWallValid, d.leftWallCm, FUNNEL_SIDE_CAP_CM) >=
         cappedSideCm(d.rightWallValid, d.rightWallCm, FUNNEL_SIDE_CAP_CM);
}

void beginRecovery(const SensorData &d, bool diagBlocked, bool leftBlocked, unsigned long now) {
  const bool left = recoverLeft(d, diagBlocked, leftBlocked);
  if (!recovery.begin(left, now)) {
    Serial.println(F("RECOVERY tries used up -> STOP"));
    stopStage();
    return;
  }
  Serial.print(F("RECOVERY try ")); Serial.print(recovery.tries());
  Serial.println(left ? F(": back, then LEFT") : F(": back, then RIGHT"));
}

// True while something is in the way. Stops at once, reverses if it stays.
bool handleBlocked(const SensorData &d, bool blockedAhead, unsigned long now) {
  // Stage 3 steers away from the side readings itself; only the front reverses it.
  const bool sides = current != STAGE_WALL;
  const bool diagBlocked = sides && diagWithin(d, RECOVERY_DIAG_CM);
  const bool leftBlocked = sides && d.leftWallValid && d.leftWallCm <= RECOVERY_LEFT_CM;
  const bool blocked = blockedAhead || diagBlocked || leftBlocked;
  if (recovery.blockedConfirmed(blocked, now)) beginRecovery(d, diagBlocked, leftBlocked, now);
  else if (blocked) stopMotion();
  return blocked;
}

void runRecovery(unsigned long now) {
  const RecoveryPhase phase = recovery.phase(now);
  if (phase == RecoveryPhase::Backing) { driveContinuous(-RECOVERY_SPEED, 0); return; }
  if (phase == RecoveryPhase::Turning) {
    driveContinuous(0, recovery.turnLeft() ? RECOVERY_TURN_STEER : -RECOVERY_TURN_STEER);
    return;
  }
  stopMotion();
  Serial.println(F("RECOVERY done -> resume stage"));
  if (current == STAGE_WALL) resumeWall(now);
  else resumeFunnel(now);
}

// Stage 4 waits for the path to clear instead.
bool holdForFront(const SensorData &d, bool blockedAhead) {
  if (blockedAhead && !emergencyLatched) {
    emergencyLatched = true;
    Serial.print(F("SAFETY STOP: front ")); Serial.print(d.frontCm, 1); Serial.println(F(" cm."));
  }
  if (emergencyLatched && d.frontValid && d.frontCm >= FRONT_EMERGENCY_CLEAR_CM) {
    emergencyLatched = false;
    Serial.println(F("Front clear; resuming."));
  }
  if (emergencyLatched) stopMotion();
  return emergencyLatched;
}

// A timed wadi pivot does not drive forward; a stop would cut its angle short.
bool guardFront(const SensorData &d, unsigned long now) {
  if (current == STAGE_WADI && wadiPivoting(now)) return false;
  const bool blockedAhead = frontBlocked(d);
  return recoverable() ? handleBlocked(d, blockedAhead, now) : holdForFront(d, blockedAhead);
}
} // namespace

void startStage(uint8_t stage) {
  stopMotion();
  recovery.reset();
  emergencyLatched = false;
  if (stage < STAGE_OPEN || stage > STAGE_LIGHT) {
    current = STAGE_NONE;
    Serial.println(F("Unknown stage."));
    return;
  }
  setStageSensorLogging(stage == STAGE_OPEN || stage == STAGE_FUNNEL);
  if (stage == STAGE_FUNNEL) resetDistanceFilters();
  if (stage == STAGE_WADI) resetWadiTilt();
  resetLightRef();
  beginStage(stage, millis(), false);
}

void stopStage() {
  if (current != STAGE_NONE) Serial.println(F("Stage stopped."));
  current = STAGE_NONE;
  setStageSensorLogging(false);
  emergencyLatched = false;
  recovery.reset();
  stopMotion();
}

bool stageRunning() { return current != STAGE_NONE; }
uint8_t currentStage() { return static_cast<uint8_t>(current); }

void runStageManager() {
  if (current == STAGE_NONE) return;
  const SensorData &d = latestSensorData();
  const unsigned long now = millis();
  updateLightRef(d);
  if (recovery.active()) { runRecovery(now); return; }
  if (guardFront(d, now)) return;
  const uint8_t next = runCurrent(d, now);
  if (next == STAGE_NONE) stopStage();
  else if (next != current) beginStage(next, now, current == STAGE_WALL && wallEndReached());
}
