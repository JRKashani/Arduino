#include "StageManager.h"
#include "DEFINE.h"
#include "Log.h"
#include "MotionCapsule.h"
#include "SensorsCapsule.h"
#include "WadiStage.h"
#include "LightStage.h"
#include <Control.h>
#include <Recovery.h>

namespace {
Stage current = STAGE_NONE;
bool emergencyLatched = false;
Recovery recovery({RECOVERY_HOLD_MS, RECOVERY_BACK_MS, RECOVERY_TURN_MS,
                   RECOVERY_WINDOW_MS, RECOVERY_MAX_TRIES});
float steerTrend = 0.0f; // about 1 s low-pass of the steer sent while driving forward
unsigned long steerTrendMs = 0;

enum class EntryMode : uint8_t { Approach, Settling, CenterDrive };
EntryMode entryMode = EntryMode::Approach;
EntryMode entryAfterSettle = EntryMode::CenterDrive;
unsigned long entrySettleStartMs = 0;
unsigned long approachStartMs = 0;
unsigned long funnelExitStartMs = 0;
bool funnelExitPending = false;
bool funnelNarrowSeen = false;
bool centerRateInit = false;
float centerPrevErrorCm = 0.0f;
unsigned long centerPrevMs = 0;
float centerRateFilt = 0.0f; // low-passed d(L - R)/dt, cm/s
int centerSteerCmd = 0;
unsigned long centerSteerMs = 0;
unsigned long centerLastValidMs = 0;

void resetWallStage();
void resetCornerCounts();
void enterWadi(unsigned long now, const __FlashStringHelper *why);

const __FlashStringHelper *entryModeName(EntryMode mode) {
  switch (mode) {
    case EntryMode::Approach: return F("APPROACH");
    case EntryMode::Settling: return F("SETTLING");
    case EntryMode::CenterDrive: return F("CENTER");
  }
  return F("UNKNOWN");
}

void logEntryDecision(const __FlashStringHelper *decision) {
  Serial.print(F("ENTRY stage=")); Serial.print(static_cast<uint8_t>(current));
  Serial.print(F(" t=")); Serial.print(millis());
  Serial.print(F("ms state=")); Serial.print(entryModeName(entryMode));
  Serial.print(F(" decision=")); Serial.println(decision);
}
static_assert(STAGE1_WALL_TARGET_CM > FRONT_EMERGENCY_STOP_CM,
              "Stage 1 target must be above the front safety stop");

void resetCenterDrive() {
  centerRateInit = false;
  centerRateFilt = 0.0f;
  centerSteerCmd = 0;
  centerSteerMs = millis();
  centerLastValidMs = millis();
}

void settleEntryReadings(EntryMode next) {
  stopMotion();
  resetDistanceFilters();
  entrySettleStartMs = millis();
  entryAfterSettle = next;
  entryMode = EntryMode::Settling;
  if (next == EntryMode::CenterDrive) resetCenterDrive();
  Serial.print(F("ENTRY filters reset; settle_ms=")); Serial.print(ENTRY_MEASURE_SETTLE_MS);
  Serial.print(F(" next=")); Serial.println(entryModeName(next));
}

// The left wall ends at the funnel exit while the right wall continues. The wide
// mouth also loses the left laser, so the exit only counts once the funnel closed in.
bool funnelExitConfirmed(const SensorData &d) {
  if (d.leftWallValid && d.rightWallValid &&
      d.leftWallCm + d.rightWallCm <= STAGE2_NARROW_WIDTH_CM) funnelNarrowSeen = true;
  if (!funnelNarrowSeen || d.leftWallValid || !d.rightWallValid) {
    funnelExitPending = false;
    return false;
  }
  if (!funnelExitPending) { funnelExitPending = true; funnelExitStartMs = millis(); }
  return millis() - funnelExitStartMs >= FUNNEL_EXIT_CONFIRM_MS;
}

void handOffToWallFollow() {
  logEntryDecision(F("STOP; left wall gone; hand off to STAGE 3"));
  stopMotion();
  setStageSensorLogging(false);
  current = STAGE_WALL;
  resetWallStage();
  resetCornerCounts();
  Serial.println(F("STAGE 2 complete -> STAGE 3: right-wall follow."));
}

// The ultrasonic misses angled walls that the front-right sensor still sees.
bool diagClose(const SensorData &d) {
  return d.rightDiagValid && d.rightDiagCm <= STAGE1_DIAG_STOP_CM;
}

// A laser with no return is looking at open space or a glancing wall.
float cappedSideCm(bool valid, float cm) {
  return valid ? min(cm, STAGE2_SIDE_CAP_CM) : STAGE2_SIDE_CAP_CM;
}

void updateCenterRate(float errorCm, unsigned long now) {
  if (!centerRateInit) {
    centerRateInit = true;
    centerPrevErrorCm = errorCm;
    centerPrevMs = now;
  } else if (now - centerPrevMs >= WALL_FOLLOW_DERIV_INTERVAL_MS) {
    const float dt = (now - centerPrevMs) / 1000.0f;
    const float raw = constrain((errorCm - centerPrevErrorCm) / dt,
                                -STAGE2_RATE_MAX_CMPS, STAGE2_RATE_MAX_CMPS);
    centerRateFilt = WALL_FOLLOW_DERIV_LPF_ALPHA * raw +
                     (1.0f - WALL_FOLLOW_DERIV_LPF_ALPHA) * centerRateFilt;
    centerPrevErrorCm = errorCm;
    centerPrevMs = now;
  }
}

bool funnelWallsInRange(const SensorData &d) {
  return d.leftWallValid && d.rightWallValid &&
         d.leftWallCm + d.rightWallCm <= STAGE1_FUNNEL_WIDTH_CM;
}

// Stage 2: steer on L - R while moving. Positive means nearer the right wall,
// and positive steer goes left. The front range plays no part in centering.
void runCenterDrive(const SensorData &d) {
  if (funnelExitConfirmed(d)) { handOffToWallFollow(); return; }
  const unsigned long now = millis();
  if (d.leftWallValid || d.rightWallValid) centerLastValidMs = now;
  if (now - centerLastValidMs >= STAGE2_BLIND_MAX_MS) {
    logEntryDecision(F("STOP; both side readings lost"));
    stopMotion();
    return;
  }
  const float errorCm = cappedSideCm(d.leftWallValid, d.leftWallCm) -
                        cappedSideCm(d.rightWallValid, d.rightWallCm);
  updateCenterRate(errorCm, now);
  const int pd = steerFromPD(errorCm, centerRateFilt, STAGE2_CENTER_KP, STAGE2_CENTER_KD,
                             STAGE2_MAX_STEER, STAGE2_DEADBAND_CM);
  const int away = d.rightDiagValid
      ? rampByProximity(d.rightDiagCm, CORNER_R45_START_CM, CORNER_R45_FULL_CM, STAGE2_MAX_STEER) : 0;
  const int target = addAwaySteer(pd, away);
  centerSteerCmd = slewLimit(centerSteerCmd, target, WALL_FOLLOW_STEER_SLEW_PER_S,
                             (now - centerSteerMs) / 1000.0f);
  centerSteerMs = now;
  const int speed = scaleSpeedBySteer(STAGE2_DRIVE_PWM, STAGE2_MIN_PWM, centerSteerCmd, STAGE2_MAX_STEER);
  driveContinuous(speed, centerSteerCmd);
  STAGE_LOG(
    Serial.print(F("ENTRY center L=")); Serial.print(d.leftWallCm, 1);
    Serial.print(F(" R=")); Serial.print(d.rightWallCm, 1);
    Serial.print(F(" rate=")); Serial.print(centerRateFilt, 1);
    Serial.print(F(" steer=")); Serial.print(centerSteerCmd);
    Serial.print(F(" spd=")); Serial.println(speed));
}

// Stage 1 only has to get here: both funnel walls, or anything close ahead.
bool approachDone(const SensorData &d) {
  if (funnelWallsInRange(d) || diagClose(d)) return true;
  return d.frontValid && min(d.frontCm, d.frontRawCm + ULTRASONIC_FRONT_FORWARD_OFFSET_CM)
                             <= STAGE1_WALL_TARGET_CM;
}

void enterFunnel() {
  logEntryDecision(F("funnel reached; hand off to STAGE 2"));
  current = STAGE_FUNNEL;
  entryMode = EntryMode::CenterDrive;
  funnelExitPending = false;
  resetCenterDrive();
  Serial.println(F("STAGE 1 complete -> STAGE 2: centering."));
}

// Stage 1: the operator aims the robot down the funnel, so it drives straight and
// leaves all centering to Stage 2. A missing front echo is normal at this range.
void runApproach(const SensorData &d) {
  if (approachDone(d)) { enterFunnel(); return; }
  if (millis() - approachStartMs >= STAGE1_MAX_MS) {
    Serial.println(F("ENTRY no funnel in time -> STOP"));
    stopStage();
    return;
  }
  driveContinuous(STAGE1_APPROACH_PWM, STAGE1_STEER_TRIM, MOTION_STRAIGHT_BIAS);
}

void runEntryStages(const SensorData &d) {
  if (entryMode == EntryMode::Settling) {
    if (millis() - entrySettleStartMs >= ENTRY_MEASURE_SETTLE_MS) {
      logEntryDecision(F("fresh-reading wait finished; enter next state"));
      entryMode = entryAfterSettle;
      Serial.print(F("ENTRY state=")); Serial.println(entryModeName(entryMode));
    } else {
      logEntryDecision(F("STOP; wait for filters to refill"));
    }
    return;
  }
  if (entryMode == EntryMode::Approach) runApproach(d);
  else runCenterDrive(d);
}

// Stage 3 derivative-term state (approach rate of the right-wall distance).
bool wallDerivInit = false;
float wallPrevErrorMm = 0.0f;
unsigned long wallPrevDerivMs = 0;
float wallDErrFilt = 0.0f; // low-passed dError, mm/s
// Slew-limiter state: last steer command actually sent and when.
int lastSteerCmd = 0;
unsigned long lastSteerMs = 0;

// Stage 3 wall-end / outside-corner state.
enum class WallMode : uint8_t { Follow, Corner, Done };
WallMode wallMode = WallMode::Follow;
uint8_t wallFarCount = 0;
unsigned long wallLastValidMs = 0;
unsigned long wallFarSinceMs = 0;
// The course order is fixed: inner corners, then the wall end at the wadi.
uint8_t innerCornersSeen = 0;
uint8_t outerCornersSeen = 0;
unsigned long innerCornerLastMs = 0;
unsigned long cornerStartMs = 0;
float cornerMinCm = 0.0f; // closest right reading since the new wall appeared
int cornerPivotCmd = 0;   // steer of the pivot in progress, 0 = none
bool cornerActive = false; // inside-corner anticipation currently steering
bool wallAcquired = false; // right wall seen close since this Stage 3 start or recovery
unsigned long wallStageStartMs = 0;

void resetWallFollowState() {
  wallDerivInit = false;
  wallDErrFilt = 0.0f;
}

void resetCornerCounts() {
  innerCornersSeen = 0;
  outerCornersSeen = 0;
  innerCornerLastMs = 0;
}

// One inner corner flickers on and off for several seconds; count the cluster once.
void countInnerCorner(unsigned long now) {
  if (innerCornersSeen == 0 || now - innerCornerLastMs >= STAGE3_INNER_CORNER_GAP_MS) {
    if (innerCornersSeen < 255) innerCornersSeen++;
    Serial.print(F("WALL3 inner corner ")); Serial.println(innerCornersSeen);
  }
  innerCornerLastMs = now;
}

bool wadiIsNext() {
  return STAGE3_COUNT_CORNERS &&
         innerCornersSeen >= STAGE3_INNER_CORNERS_BEFORE_WADI &&
         outerCornersSeen >= STAGE3_OUTER_CORNERS_BEFORE_WADI;
}

void resetWallStage() {
  resetWallFollowState();
  wallAcquired = false;
  wallStageStartMs = millis();
  lastSteerCmd = 0;
  lastSteerMs = millis();
  wallMode = WallMode::Follow;
  wallFarCount = 0;
  wallLastValidMs = millis();
  wallFarSinceMs = millis();
  cornerActive = false;
  resetWadiTilt();
}

// The raw reading reacts at once; the filtered one lags by several samples.
// A no-target code is a glancing beam, not a far wall.
bool rightReadsFar(const SensorData &d) {
  return d.rightRawMm >= WALL_END_RAW_MM && d.rightRawMm < LASER_NO_TARGET_MM;
}

bool rightWallUsable(const SensorData &d) { return d.rightWallValid && !rightReadsFar(d); }

// Stage 3 starts angled at the funnel exit, or after a recovery, with the right
// wall far or unseen. A wall end only counts once the wall has been close.
bool wallFound(const SensorData &d, unsigned long now) {
  if (!wallAcquired && ((rightWallUsable(d) && d.rightWallCm <= STAGE3_ACQUIRE_CM) ||
                        now - wallStageStartMs >= STAGE3_ACQUIRE_MAX_MS)) {
    wallAcquired = true;
    Serial.println(F("WALL3 wall found"));
  }
  return wallAcquired;
}

// Before the wall is found, a far or missing wall steers gently toward it.
float wallErrorMm(const SensorData &d) {
  const float errorMm = d.rightWallCm * 10.0f - (float)RIGHT_WALL_FOLLOW_TARGET_MM;
  if (wallAcquired) return errorMm;
  return rightWallUsable(d) ? min(errorMm, STAGE3_ACQUIRE_ERR_MM) : STAGE3_ACQUIRE_ERR_MM;
}

// Leaving an inside corner the left yaw sweeps the side laser out for up to a
// second. Turning right there aims the robot at the next wall, so a far reading
// during a left turn must last before it counts.
bool wallEnded(const SensorData &d, unsigned long now) {
  if (d.rightWallValid) wallLastValidMs = now;
  const bool far = rightReadsFar(d);
  if (!far) wallFarSinceMs = now;
  wallFarCount = far && wallFarCount < 255 ? wallFarCount + 1 : 0;
  const bool confirmed = lastSteerCmd > 0
      ? now - wallFarSinceMs >= WALL_END_LEFT_HOLD_MS
      : wallFarCount >= WALL_LOST_CONFIRM_COUNT;
  return confirmed || now - wallLastValidMs >= WALL_INVALID_HOLD_MS;
}

void startCorner(const SensorData &d, unsigned long now) {
  wallMode = WallMode::Corner;
  cornerStartMs = now;
  cornerMinCm = CORNER_REACQUIRE_CM;
  cornerPivotCmd = 0;
  resetWallFollowState();
  Serial.print(F("WALL3 wall lost (raw=")); Serial.print(d.rightRawMm);
  Serial.println(F("mm) -> CORNER right"));
}

// The range to a straight wall is shortest when the robot is square to it, so
// the first rise after falling means parallel, whatever the corner angle was.
bool cornerParallel(const SensorData &d) {
  if (!d.rightWallValid || d.rightRawMm > CORNER_REACQUIRE_CM * 10.0f ||
      d.rightWallCm > CORNER_REACQUIRE_CM) return false;
  if (d.rightWallCm < cornerMinCm) cornerMinCm = d.rightWallCm;
  return d.rightWallCm >= cornerMinCm + CORNER_PARALLEL_RISE_CM ||
         d.rightWallCm * 10.0f <= (float)RIGHT_WALL_FOLLOW_TARGET_MM;
}

bool frontTooClose(const SensorData &d) {
  if (!d.frontValid) return false;
  const float frontCm = min(d.frontCm, d.frontRawCm + ULTRASONIC_FRONT_FORWARD_OFFSET_CM);
  return frontCm <= CORNER_PIVOT_FRONT_CM;
}

// Steer on the front-right sensor: right while that side is open, left when a
// surface closes in, so the arc follows whatever shape the corner has.
int cornerArcSteer(const SensorData &d) {
  if (!d.rightDiagValid) return -CORNER_STEER;
  const float steer = CORNER_DIAG_GAIN * (d.rightDiagCm - CORNER_DIAG_TARGET_CM);
  return -constrain((int)steer, -CORNER_STEER, CORNER_STEER);
}

// One direction per pivot: flipping as the sensors sweep would hold it in place.
int cornerPivotSteer(const SensorData &d) {
  if (cornerPivotCmd == 0) {
    const bool rightBlocked = d.rightDiagValid && d.rightDiagCm <= CORNER_DIAG_TARGET_CM;
    cornerPivotCmd = rightBlocked ? CORNER_PIVOT_STEER : -CORNER_PIVOT_STEER;
  }
  return cornerPivotCmd;
}

void driveCorner(const SensorData &d, unsigned long now) {
  const bool pivot = frontTooClose(d);
  if (!pivot) cornerPivotCmd = 0;
  const int steer = pivot ? cornerPivotSteer(d) : cornerArcSteer(d);
  driveContinuous(pivot ? 0 : CORNER_SPEED, steer);
  lastSteerCmd = steer;
  lastSteerMs = now;
}

void runCorner(const SensorData &d, unsigned long now) {
  if (cornerParallel(d)) {
    wallMode = WallMode::Follow;
    wallFarCount = 0;
    wallLastValidMs = now;
    Serial.print(F("WALL3 wall reacquired at ")); Serial.print(d.rightWallCm, 1);
    Serial.print(F("cm after ")); Serial.print(now - cornerStartMs);
    Serial.println(F("ms -> FOLLOW"));
    return;
  }
  if (now - cornerStartMs >= CORNER_TIMEOUT_MS) {
    wallMode = WallMode::Done;
    stopMotion();
    Serial.println(F("WALL3 search timeout (end of wall?) -> STOP"));
    return;
  }
  driveCorner(d, now);
}

// Returns true if the caller should skip PD following this loop.
bool handleWallLost(const SensorData &d) {
  const unsigned long now = millis();
  if (wallMode == WallMode::Done) { stopMotion(); return true; }
  if (wallMode == WallMode::Corner) {
    runCorner(d, now);
    return wallMode != WallMode::Follow;
  }
  if (!wallFound(d, now)) {
    wallLastValidMs = now;
    wallFarSinceMs = now;
    wallFarCount = 0;
    return false;
  }
  if (wallEnded(d, now)) {
    if (wadiIsNext()) { enterWadi(now, F("wall end after the inner corners")); return true; }
    outerCornersSeen++;
    startCorner(d, now);
    driveCorner(d, now);
    return true;
  }
  // Unconfirmed far or dropped readings: keep the last command, skip PD.
  return rightReadsFar(d) || !d.rightWallValid;
}

void enterWadi(unsigned long now, const __FlashStringHelper *why) {
  current = STAGE_WADI;
  startWadi(now);
  Serial.print(F("WALL3 ")); Serial.print(why); Serial.println(F(" -> STAGE 4"));
}

// Stage 3: follow the wall on the right at RIGHT_WALL_FOLLOW_TARGET_MM (measured
// from the robot center; the sensor layer already reports center-relative cm).
void runWallFollow(const SensorData &d) {
  if (wadiTiltConfirmed(millis())) {
    enterWadi(millis(), F("sustained tilt"));
    return;
  }
  if (handleWallLost(d)) return; // searching for / waiting on a lost wall
  const float errorMm = wallErrorMm(d);

  // Approach rate (mm/s), recomputed on a fixed cadence for a stable dt and
  // low-passed to tame laser noise. d(error)/dt is a heading proxy: negative
  // means closing on the wall.
  const unsigned long now = millis();
  // The physical approach-rate cap grows with speed; the gains shrink with it.
  const int plannedSpeed = adjustedSpeed(DRIVE_SPEED);
  const float gainScale = speedGainScale(plannedSpeed, DRIVE_SPEED,
                                         WALL_GAIN_SCALE_MIN, WALL_GAIN_SCALE_MAX);
  const float dErrMax = WALL_FOLLOW_DERR_MAX_MMPS * max(plannedSpeed, DRIVE_SPEED) / DRIVE_SPEED;
  if (!wallDerivInit) {
    wallDerivInit = true;
    wallPrevErrorMm = errorMm;
    wallPrevDerivMs = now;
    wallDErrFilt = 0.0f;
  } else if (now - wallPrevDerivMs >= WALL_FOLLOW_DERIV_INTERVAL_MS) {
    const float dt = (now - wallPrevDerivMs) / 1000.0f;
    const float raw = constrain((errorMm - wallPrevErrorMm) / dt,
                                -dErrMax, dErrMax);
    wallDErrFilt = WALL_FOLLOW_DERIV_LPF_ALPHA * raw +
                   (1.0f - WALL_FOLLOW_DERIV_LPF_ALPHA) * wallDErrFilt;
    wallPrevErrorMm = errorMm;
    wallPrevDerivMs = now;
  }

  const int corr = steerFromPD(errorMm, wallDErrFilt, WALL_FOLLOW_GAIN * gainScale,
                               WALL_FOLLOW_DERIV_GAIN * gainScale, WALL_FOLLOW_MAX_STEER,
                               WALL_FOLLOW_DEADBAND_MM);
  // Hardware sign (verified from the crash-into-wall logs): a POSITIVE command
  // steers the robot away from the right wall, negative steers toward it.
  // error > 0 (too far) must steer toward the wall => command = -corr.
  // Dead-zone compensation only while actually correcting distance, so the
  // robot does not dither around the target from D-term noise.
  const bool correcting = fabs(errorMm) > WALL_FOLLOW_DEADBAND_MM;
  const int pdCmd = correcting ? compensateDeadzone(-corr, STEER_DEADZONE_COMP) : -corr;

  // Inside corner anticipation: a wall closing in ahead (nose) or ahead-right
  // (45 deg) adds away-steer before the side laser reaches the new segment.
  const int cornerFront = d.frontValid
      ? rampByProximity(d.frontCm, CORNER_FRONT_START_CM, CORNER_FRONT_FULL_CM, CORNER_MAX_STEER) : 0;
  const int cornerR45 = d.rightDiagValid
      ? rampByProximity(d.rightDiagCm, CORNER_R45_START_CM, CORNER_R45_FULL_CM, CORNER_MAX_STEER) : 0;
  const int cornerAway = max(cornerFront, cornerR45);
  // While a corner is ahead, take the more-away command so PD (e.g. its D term
  // reacting to the turn) cannot cancel the corner turn; PD still wins if it
  // wants even more away. With no corner, PD alone (it must be able to steer
  // toward the wall).
  const int targetCmd = constrain(cornerAway > 0 ? max(pdCmd, cornerAway) : pdCmd,
                                  -WALL_FOLLOW_MAX_STEER, WALL_FOLLOW_MAX_STEER);
  // Slew limit: no bang-bang flips between +-max within a loop or two.
  const int steerCmd = slewLimit(lastSteerCmd, targetCmd, WALL_FOLLOW_STEER_SLEW_PER_S,
                                 (now - lastSteerMs) / 1000.0f);
  lastSteerCmd = steerCmd;
  lastSteerMs = now;

  if (cornerAway > 0 && !cornerActive) {
    cornerActive = true;
    countInnerCorner(now);
    Serial.print(F("WALL3 inside corner ahead: front="));
    if (d.frontValid) Serial.print(d.frontCm, 1); else Serial.print(F("--"));
    Serial.print(F("cm r45="));
    if (d.rightDiagValid) Serial.print(d.rightDiagCm, 1); else Serial.print(F("--"));
    Serial.println(F("cm -> steer away"));
  } else if (cornerAway == 0 && cornerActive) {
    cornerActive = false;
    Serial.println(F("WALL3 corner cleared -> PD only"));
  }

  // Slow down while correcting hard: less sideways travel per heading change.
  const int speed = scaleSpeedBySteer(DRIVE_SPEED, WALL_FOLLOW_MIN_SPEED,
                                      steerCmd, WALL_FOLLOW_MAX_STEER);
  driveContinuous(speed, steerCmd);

  STAGE_LOG(
    Serial.print(F("WALL3 rWall=")); Serial.print(d.rightWallCm, 1);
    Serial.print(F("cm err=")); Serial.print(errorMm, 0);
    Serial.print(F("mm dErr=")); Serial.print(wallDErrFilt, 0);
    Serial.print(F("mm/s steer=")); Serial.print(steerCmd);
    Serial.print(steerCmd > 0 ? F(" away") : (steerCmd < 0 ? F(" toward") : F(" hold")));
    if (corr != 0 && abs(corr) >= WALL_FOLLOW_MAX_STEER) Serial.print(F(" CLAMPED"));
    Serial.print(F(" spd=")); Serial.print(speed);
    Serial.print(F(" front="));
    if (d.frontValid) Serial.print(d.frontCm, 1); else Serial.print(F("--"));
    Serial.print(F("cm r45="));
    if (d.rightDiagValid) Serial.print(d.rightDiagCm, 1); else Serial.print(F("--"));
    Serial.print(F("cm tgt=")); Serial.print(targetCmd);
    Serial.print(F(" pd=")); Serial.print(pdCmd);
    Serial.print(F(" crn=")); Serial.println(cornerAway));
}

// Stage 2 only while centering: its timed turns must not be interrupted.
bool recoverableNow() {
  if (current == STAGE_FUNNEL) return entryMode == EntryMode::CenterDrive;
  return current == STAGE_WALL && wallMode != WallMode::Done;
}

void resumeAfterRecovery() {
  Serial.println(F("RECOVERY done -> resume stage"));
  if (current == STAGE_WALL) {
    resetWallStage();
  } else {
    funnelExitPending = false;
    resetCenterDrive();
  }
}

void runRecovery(unsigned long now) {
  const RecoveryPhase phase = recovery.phase(now);
  if (phase == RecoveryPhase::Idle) { stopMotion(); resumeAfterRecovery(); return; }
  if (phase == RecoveryPhase::Backing) { driveContinuous(-RECOVERY_SPEED, 0); return; }
  driveContinuous(0, recovery.turnLeft() ? RECOVERY_TURN_STEER : -RECOVERY_TURN_STEER);
}

void updateSteerTrend(unsigned long now) {
  const float alpha = min(1.0f, (now - steerTrendMs) / 1000.0f / RECOVERY_TREND_TAU_S);
  steerTrendMs = now;
  if (appliedSpeed() > 0) steerTrend += alpha * (appliedSteer() - steerTrend);
}

// A front-right block puts the wall on that side. Otherwise the steering that has
// just carried the robot into something is the thing to undo: the side lasers
// look past a wall the robot is angled at, so they mislead here.
bool recoverLeft(const SensorData &d, bool diagBlocked, bool leftBlocked) {
  if (leftBlocked) return false;
  if (diagBlocked) return true;
  if (steerTrend > RECOVERY_TREND_STEER) return false;
  if (steerTrend < -RECOVERY_TREND_STEER) return true;
  return cappedSideCm(d.leftWallValid, d.leftWallCm) >=
         cappedSideCm(d.rightWallValid, d.rightWallCm);
}

void beginRecovery(const SensorData &d, bool diagBlocked, bool leftBlocked, unsigned long now) {
  const bool left = recoverLeft(d, diagBlocked, leftBlocked);
  steerTrend = 0.0f;
  if (!recovery.begin(left, now)) {
    Serial.println(F("RECOVERY tries used up -> STOP"));
    stopStage();
    return;
  }
  Serial.print(F("RECOVERY try ")); Serial.print(recovery.tries());
  Serial.println(left ? F(": back, then LEFT") : F(": back, then RIGHT"));
}

// True while something is in the way. Stops at once, reverses if it stays.
bool handleBlocked(const SensorData &d, bool frontBlocked, unsigned long now) {
  const bool diagBlocked = d.rightDiagValid && d.rightDiagCm <= RECOVERY_DIAG_CM;
  const bool leftBlocked = d.leftWallValid && d.leftWallCm <= RECOVERY_LEFT_CM;
  const bool blocked = frontBlocked || diagBlocked || leftBlocked;
  if (recovery.blockedConfirmed(blocked, now)) beginRecovery(d, diagBlocked, leftBlocked, now);
  else if (blocked) stopMotion();
  return blocked;
}

void enterLight() {
  current = STAGE_LIGHT;
  startLight(millis());
  Serial.println(F("STAGE 4 complete -> STAGE 5: drive to the light."));
}
} // namespace

void startStage(uint8_t stage) {
  stopMotion();
  recovery.reset();
  steerTrend = 0.0f;
  steerTrendMs = millis();
  setStageSensorLogging(stage == STAGE_OPEN || stage == STAGE_FUNNEL);
  emergencyLatched = false;
  if (stage == STAGE_OPEN) {
    current = STAGE_OPEN;
    entryMode = EntryMode::Approach;
    funnelNarrowSeen = false;
    approachStartMs = millis();
    Serial.println(F("STAGE 1: straight to the funnel -> Stage 2. S/X stops."));
    Serial.println(F("ENTRY full logging ON: every sensor update and decision. USnew marks fresh ultrasonic samples."));
  } else if (stage == STAGE_FUNNEL) {
    current = STAGE_FUNNEL;
    funnelExitPending = false;
    funnelNarrowSeen = false;
    Serial.println(F("STAGE 2: funnel centering; start already aligned along funnel. S/X stops."));
    Serial.println(F("ENTRY full logging ON: every sensor update and decision. USnew marks fresh ultrasonic samples."));
    settleEntryReadings(EntryMode::CenterDrive);
  } else if (stage == STAGE_WALL) {
    current = STAGE_WALL;
    resetWallStage();
    resetCornerCounts();
    Serial.print(F("STAGE 3: right-wall follow @")); Serial.print(RIGHT_WALL_FOLLOW_TARGET_MM / 10);
    Serial.println(F(" cm. S/X stops."));
  } else if (stage == STAGE_WADI) {
    current = STAGE_WADI;
    resetWadiTilt();
    startWadi(millis());
    Serial.println(F("STAGE 4: wadi, steering on roll. S/X stops."));
  } else if (stage == STAGE_LIGHT) {
    current = STAGE_LIGHT;
    startLight(millis());
    Serial.println(F("STAGE 5: drive to the light, stop short of it. S/X stops."));
  } else if (stage >= STAGE_OPEN && stage <= STAGE_LIGHT) {
    current = STAGE_NONE;
    Serial.print(F("Stage ")); Serial.print(stage);
    Serial.println(F(" not implemented yet."));
  } else {
    current = STAGE_NONE;
    Serial.println(F("Unknown stage."));
  }
}

void stopStage() {
  if (current != STAGE_NONE) Serial.println(F("Stage stopped."));
  current = STAGE_NONE;
  setStageSensorLogging(false);
  emergencyLatched = false;
  recovery.reset();
  steerTrend = 0.0f;
  steerTrendMs = millis();
  resetWallStage();
  stopMotion();
}

bool stageRunning() { return current != STAGE_NONE; }
uint8_t currentStage() { return static_cast<uint8_t>(current); }

void runStageManager() {
  if (current == STAGE_NONE) return;
  const SensorData &d = latestSensorData();
  const unsigned long now = millis();
  if (recovery.active()) { runRecovery(now); return; }
  updateSteerTrend(now);

  // Safety override: stop if something is close ahead. Latched so we report it
  // once and stay stopped until the path clears.
  const bool entryStage = current == STAGE_OPEN || current == STAGE_FUNNEL;
  const float safetyFrontCm = entryStage
      ? min(d.frontCm, d.frontRawCm + ULTRASONIC_FRONT_FORWARD_OFFSET_CM)
      : d.frontCm;
  // A corner pivots clear of the wall on the spot, so it must not freeze here.
  const bool cornering = current == STAGE_WALL && wallMode == WallMode::Corner;
  // Stage 1 hands anything close to Stage 2, which can recover from it.
  // Stages 1 and 5 end on their own front distance.
  const bool frontBlocked = !cornering && current != STAGE_OPEN && current != STAGE_LIGHT && d.frontValid &&
                            safetyFrontCm <= FRONT_EMERGENCY_STOP_CM;
  if (recoverableNow() && handleBlocked(d, frontBlocked, now)) return;
  if (frontBlocked) {
    stopMotion();
    // A cancelled timed turn cannot be resumed or counted as a completed turn.
    if (entryStage) {
      logEntryDecision(F("STOP_AND_CANCEL; front at/below emergency threshold"));
      Serial.print(F("ENTRY safety front_used_cm=")); Serial.print(safetyFrontCm, 1);
      Serial.print(F(" threshold_cm=")); Serial.println(FRONT_EMERGENCY_STOP_CM, 1);
      Serial.println(F("ENTRY front safety stop -> stage cancelled. Reposition before restarting 1/2."));
      stopStage();
      return;
    }
    if (!emergencyLatched) {
      emergencyLatched = true;
      Serial.print(F("SAFETY STOP: front ")); Serial.print(d.frontCm, 1);
      Serial.println(F(" cm."));
    }
    return;
  }
  if (emergencyLatched && d.frontValid && d.frontCm >= FRONT_EMERGENCY_CLEAR_CM) {
    emergencyLatched = false;
    Serial.println(F("Front clear; resuming."));
  }
  if (emergencyLatched) { stopMotion(); return; }

  switch (current) {
    case STAGE_OPEN: runEntryStages(d); break;
    case STAGE_FUNNEL: runEntryStages(d); break;
    case STAGE_WALL: runWallFollow(d); break;
    case STAGE_WADI:
      if (!runWadi(millis())) { if (wadiCrossed()) enterLight(); else stopStage(); }
      break;
    case STAGE_LIGHT: if (!runLight(d, millis())) stopStage(); break;
    default: stopStage(); break;
  }
}
