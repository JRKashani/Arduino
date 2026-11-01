#include "StageManager.h"
#include "DEFINE.h"
#include "Log.h"
#include "MotionCapsule.h"
#include "SensorsCapsule.h"
#include "WadiStage.h"
#include <Control.h>
#include <Recovery.h>

namespace {
Stage current = STAGE_NONE;
bool emergencyLatched = false;
Recovery recovery({RECOVERY_HOLD_MS, RECOVERY_BACK_MS, RECOVERY_TURN_MS,
                   RECOVERY_WINDOW_MS, RECOVERY_MAX_TRIES});

enum class EntryMode : uint8_t {
  Approach, Settling, ChooseDirection, Turning, SeekEquality,
  Align45, CenterDrive
};
EntryMode entryMode = EntryMode::Approach;
EntryMode entryAfterSettle = EntryMode::ChooseDirection;
unsigned long entrySettleStartMs = 0;
TurnDirection entryFirstTurn = TurnDirection::Left;
bool entryMatchInitialized = false;
float entryPreviousMatchErrorCm = 0.0f;
unsigned long funnelExitStartMs = 0;
bool funnelExitPending = false;
bool funnelNarrowSeen = false;
float approachLastFrontCm = 0.0f;
float matchSideCm = 0.0f;
bool matchSideSet = false;
bool entryDiagStop = false; // the approach ended on the front-right sensor
unsigned long approachLastValidMs = 0;
bool centerRateInit = false;
float centerPrevErrorCm = 0.0f;
unsigned long centerPrevMs = 0;
float centerRateFilt = 0.0f; // low-passed d(L - R)/dt, cm/s
int centerSteerCmd = 0;
unsigned long centerSteerMs = 0;
unsigned long centerLastValidMs = 0;

void resetWallStage();

const __FlashStringHelper *entryModeName(EntryMode mode) {
  switch (mode) {
    case EntryMode::Approach: return F("APPROACH");
    case EntryMode::Settling: return F("SETTLING");
    case EntryMode::ChooseDirection: return F("CHOOSE_SIDE");
    case EntryMode::Turning: return F("TURN_90");
    case EntryMode::SeekEquality: return F("MATCH_FRONT_SIDE");
    case EntryMode::Align45: return F("ALIGN_45");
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
static_assert(ENTRY_TURN_CALIBRATION_INDEX < MOTOR_TURN_90DEG_COUNT,
              "Stage 1 turn calibration index out of range");
static_assert(STAGE1_WALL_TARGET_CM > FRONT_EMERGENCY_STOP_CM,
              "Stage 1 target must be above the front safety stop");

TurnDirection opposite(TurnDirection direction) {
  return direction == TurnDirection::Left ? TurnDirection::Right : TurnDirection::Left;
}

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

bool startEntryTurn(TurnDirection direction, float degrees, EntryMode next) {
  stopMotion();
  logEntryDecision(direction == TurnDirection::Left ? F("TURN_LEFT") : F("TURN_RIGHT"));
  Serial.print(F("ENTRY turn_angle_deg=")); Serial.println(degrees, 1);
  if (!turnCalibrated(direction, degrees * ENTRY_TURN_SCALE, ENTRY_TURN_CALIBRATION_INDEX)) {
    Serial.println(F("ENTRY turn rejected -> STOP"));
    stopStage();
    return false;
  }
  entryMode = next;
  Serial.print(F("ENTRY state=")); Serial.println(entryModeName(next));
  return true;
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
  Serial.println(F("STAGE 2 complete -> STAGE 3: right-wall follow."));
}

// The ultrasonic drops out at long range, so a far wall must not stall the
// approach. Close to the last range, or for long, losing it still means stop.
bool approachBlindOk() {
  return approachLastFrontCm >= STAGE1_BLIND_MIN_FRONT_CM &&
         millis() - approachLastValidMs < STAGE1_BLIND_MAX_MS;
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

// Timed turns end up to about 15 deg off, so hold the distance the turn left us at.
void driveAlongSide(const SensorData &d, float sideCm) {
  const unsigned long now = millis();
  if (!matchSideSet) { matchSideSet = true; matchSideCm = sideCm; resetCenterDrive(); }
  const float errorCm = sideCm - matchSideCm;
  updateCenterRate(errorCm, now);
  const int out = steerFromPD(errorCm, centerRateFilt, STAGE1_SIDE_KP, STAGE1_SIDE_KD,
                              STAGE2_MAX_STEER, STAGE2_DEADBAND_CM);
  const bool wallOnRight = entryFirstTurn == TurnDirection::Left;
  const int away = wallOnRight && d.rightDiagValid
      ? rampByProximity(d.rightDiagCm, CORNER_R45_START_CM, CORNER_R45_FULL_CM, STAGE2_MAX_STEER) : 0;
  const int steer = addAwaySteer(wallOnRight ? -out : out, away);
  driveContinuous(STAGE1_APPROACH_PWM, steer, MOTION_STRAIGHT_BIAS);
}

bool funnelWallsInRange(const SensorData &d) {
  return d.leftWallValid && d.rightWallValid &&
         d.leftWallCm + d.rightWallCm <= STAGE1_FUNNEL_WIDTH_CM;
}

void enterFunnelFromMatch() {
  logEntryDecision(F("STOP; both funnel walls in range; hand off to STAGE 2"));
  current = STAGE_FUNNEL;
  funnelExitPending = false;
  Serial.println(F("STAGE 1 complete -> STAGE 2: already inside the funnel."));
  settleEntryReadings(EntryMode::CenterDrive);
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
  if (entryMode == EntryMode::Approach) {
    const bool closeDiag = diagClose(d);
    if (!d.frontValid && !closeDiag) {
      if (approachBlindOk()) {
        logEntryDecision(F("DRIVE_FORWARD; front blind, last range far"));
        driveContinuous(STAGE1_BLIND_PWM, 0, MOTION_STRAIGHT_BIAS);
        return;
      }
      logEntryDecision(F("STOP; invalid front reading"));
      stopMotion(); return;
    }
    if (d.frontValid) {
      approachLastFrontCm = d.frontCm;
      approachLastValidMs = millis();
    }
    // Use the current calibrated sample too: the median can lag while closing.
    const float frontCm = d.frontValid
        ? min(d.frontCm, d.frontRawCm + ULTRASONIC_FRONT_FORWARD_OFFSET_CM) : 0.0f;
    Serial.print(F("ENTRY approach front_used_cm=")); Serial.print(frontCm, 1);
    Serial.print(F(" target_cm=")); Serial.println(STAGE1_WALL_TARGET_CM, 1);
    if (frontCm > STAGE1_WALL_TARGET_CM && !closeDiag) {
      logEntryDecision(F("DRIVE_FORWARD; front greater than target"));
      driveContinuous(STAGE1_APPROACH_PWM, 0, MOTION_STRAIGHT_BIAS);
      return;
    }
    logEntryDecision(F("STOP; target reached; prepare side comparison"));
    entryDiagStop = closeDiag;
    settleEntryReadings(EntryMode::ChooseDirection);
    Serial.print(F("ENTRY wall reached at ")); Serial.print(frontCm, 1);
    Serial.println(F("cm -> compare sides"));
    return; // compare a fresh side snapshot after stopping
  }

  if (entryMode == EntryMode::ChooseDirection) {
    stopMotion();
    if (funnelWallsInRange(d)) { enterFunnelFromMatch(); return; }
    // A side with no return is the far one. Nothing on either side cannot pick.
    if (!d.leftWallValid && !d.rightWallValid) {
      logEntryDecision(F("STOP; no side reading"));
      return;
    }
    // A close front-right surface means the wall runs that way: never turn into it.
    const bool leftCloser = entryDiagStop || diagClose(d) || !d.rightWallValid ||
        (d.leftWallValid && d.leftWallCm < d.rightWallCm);
    entryFirstTurn = leftCloser ? TurnDirection::Left : TurnDirection::Right;
    Serial.print(F("ENTRY L=")); Serial.print(d.leftWallCm, 1);
    Serial.print(F("cm R=")); Serial.print(d.rightWallCm, 1);
    Serial.println(entryFirstTurn == TurnDirection::Left
        ? F("cm -> calibrated 90 deg LEFT") : F("cm -> calibrated 90 deg RIGHT"));
    startEntryTurn(entryFirstTurn, 90.0f, EntryMode::Turning);
    return;
  }

  if (entryMode == EntryMode::SeekEquality) {
    // Left 90 -> old forward is now right. Right 90 -> it is now left.
    const bool sideValid = entryFirstTurn == TurnDirection::Left
        ? d.rightWallValid : d.leftWallValid;
    const float sideCm = entryFirstTurn == TurnDirection::Left
        ? d.rightWallCm : d.leftWallCm;
    if (!sideValid) {
      logEntryDecision(F("STOP; invalid original-wall side reading"));
      stopMotion(); return;
    }
    if (funnelWallsInRange(d)) { enterFunnelFromMatch(); return; }
    if (!d.frontValid) {
      if (millis() - approachLastValidMs < STAGE1_MATCH_BLIND_MS && !diagClose(d)) {
        logEntryDecision(F("DRIVE_FORWARD; front blind during match"));
        driveContinuous(STAGE1_BLIND_PWM, 0, MOTION_STRAIGHT_BIAS);
      } else {
        logEntryDecision(F("STOP; front blind too long"));
        stopMotion();
      }
      return;
    }
    approachLastValidMs = millis();
    const float frontCm = min(d.frontCm,
        d.frontRawCm + ULTRASONIC_FRONT_FORWARD_OFFSET_CM);
    Serial.print(F("ENTRY match front=")); Serial.print(frontCm, 1);
    Serial.print(F("cm old-forward side="));
    Serial.print(entryFirstTurn == TurnDirection::Left ? F("RIGHT ") : F("LEFT "));
    Serial.print(sideCm, 1);
    Serial.print(F("cm tolerance_cm=")); Serial.println(STAGE1_EQUAL_TOLERANCE_CM, 1);
    const float errorCm = frontCm - sideCm;
    // Stop at equality or its crossing: sampling can skip over the exact value.
    const bool crossed = entryMatchInitialized && entryPreviousMatchErrorCm > 0 && errorCm < 0;
    if (fabs(errorCm) <= STAGE1_EQUAL_TOLERANCE_CM || crossed) {
      logEntryDecision(crossed ? F("STOP; equality crossed; hand off to STAGE 2")
                             : F("STOP; distances equal within tolerance; hand off to STAGE 2"));
      current = STAGE_FUNNEL;
      Serial.println(F("STAGE 1 complete -> STAGE 2: funnel; turn back 45 deg, then center."));
      startEntryTurn(opposite(entryFirstTurn), 45.0f, EntryMode::Align45);
    } else if (errorCm < 0) {
      // Already past equality at the first measurement: forward cannot fix it.
      Serial.println(F("ENTRY front already shorter than side -> STOP; reposition."));
      stopStage();
    } else {
      logEntryDecision(F("DRIVE_FORWARD; front greater than original-wall side"));
      entryMatchInitialized = true;
      entryPreviousMatchErrorCm = errorCm;
      driveAlongSide(d, sideCm);
    }
    return;
  }

  if (entryMode == EntryMode::CenterDrive) { runCenterDrive(d); return; }

  // These phases own one timed movement; never overwrite it with live drive.
  if (motionBusy()) {
    logEntryDecision(F("CONTINUE_TIMED_MOTION; monitor front safety"));
    return;
  }
  logEntryDecision(F("TIMED_MOTION_FINISHED; advance maneuver"));
  switch (entryMode) {
    case EntryMode::Turning:
      entryMatchInitialized = false;
      matchSideSet = false;
      approachLastValidMs = millis();
      settleEntryReadings(EntryMode::SeekEquality);
      break;
    case EntryMode::Align45:
      settleEntryReadings(EntryMode::CenterDrive);
      break;
    default: break;
  }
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
unsigned long cornerStartMs = 0;
float cornerMinCm = 0.0f; // closest right reading since the new wall appeared
int cornerPivotCmd = 0;   // steer of the pivot in progress, 0 = none
bool cornerActive = false; // inside-corner anticipation currently steering

void resetWallFollowState() {
  wallDerivInit = false;
  wallDErrFilt = 0.0f;
}

void resetWallStage() {
  resetWallFollowState();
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
  if (wallEnded(d, now)) { startCorner(d, now); driveCorner(d, now); return true; }
  // Unconfirmed far or dropped readings: keep the last command, skip PD.
  return rightReadsFar(d) || !d.rightWallValid;
}

void enterWadi(unsigned long now) {
  current = STAGE_WADI;
  startWadi(now);
  Serial.println(F("WALL3 sustained roll -> STAGE 4"));
}

// Stage 3: follow the wall on the right at RIGHT_WALL_FOLLOW_TARGET_MM (measured
// from the robot center; the sensor layer already reports center-relative cm).
void runWallFollow(const SensorData &d) {
  if (wallMode != WallMode::Done && wadiTiltConfirmed(millis())) { enterWadi(millis()); return; }
  if (handleWallLost(d)) return; // searching for / waiting on a lost wall
  const float errorMm = d.rightWallCm * 10.0f - (float)RIGHT_WALL_FOLLOW_TARGET_MM;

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

void beginRecovery(const SensorData &d, bool diagBlocked, bool leftBlocked, unsigned long now) {
  const bool left = !leftBlocked &&
      (diagBlocked || cappedSideCm(d.leftWallValid, d.leftWallCm) >=
                      cappedSideCm(d.rightWallValid, d.rightWallCm));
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
} // namespace

void startStage(uint8_t stage) {
  stopMotion();
  recovery.reset();
  setStageSensorLogging(stage == STAGE_OPEN || stage == STAGE_FUNNEL);
  emergencyLatched = false;
  if (stage == STAGE_OPEN) {
    current = STAGE_OPEN;
    entryMode = EntryMode::Approach;
    entryDiagStop = false;
    funnelNarrowSeen = false;
    approachLastFrontCm = STAGE1_BLIND_MIN_FRONT_CM;
    approachLastValidMs = millis();
    Serial.print(F("STAGE 1: approach wall @")); Serial.print(STAGE1_WALL_TARGET_CM, 1);
    Serial.println(F(" cm, turn 90, match front/side -> Stage 2. S/X stops."));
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
    Serial.print(F("STAGE 3: right-wall follow @")); Serial.print(RIGHT_WALL_FOLLOW_TARGET_MM / 10);
    Serial.println(F(" cm. S/X stops."));
  } else if (stage == STAGE_WADI) {
    current = STAGE_WADI;
    resetWadiTilt();
    startWadi(millis());
    Serial.println(F("STAGE 4: wadi, steering on roll. S/X stops."));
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

  // Safety override: stop if something is close ahead. Latched so we report it
  // once and stay stopped until the path clears.
  const bool entryStage = current == STAGE_OPEN || current == STAGE_FUNNEL;
  const float safetyFrontCm = entryStage
      ? min(d.frontCm, d.frontRawCm + ULTRASONIC_FRONT_FORWARD_OFFSET_CM)
      : d.frontCm;
  // A corner pivots clear of the wall on the spot, so it must not freeze here.
  const bool cornering = current == STAGE_WALL && wallMode == WallMode::Corner;
  // A timed entry turn spins on the spot, and its sweep passes close surfaces.
  const bool spinning = entryStage && motionBusy();
  const bool frontBlocked = !cornering && !spinning && d.frontValid &&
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
    case STAGE_WADI: if (!runWadi(millis())) stopStage(); break;
    default: stopStage(); break;
  }
}
