#include "EntryStages.h"
#include "CourseScript.h"
#include "FunnelHeading.h"
#include "Log.h"
#include "MotionCapsule.h"
#include "StageManager.h"
#include "StageSensors.h"

namespace {
unsigned long approachStartMs = 0;
unsigned long exitSinceMs = 0;
unsigned long funnelDrivenMs = 0; // recoveries excluded
unsigned long lastRunMs = 0;
bool narrowSeen = false;

static_assert(STAGE1_WALL_TARGET_CM > FRONT_EMERGENCY_STOP_CM,
              "Stage 1 target must be above the front safety stop");

bool funnelWallsInRange(const SensorData &d) {
  return d.leftWallValid && d.rightWallValid &&
         d.leftWallCm + d.rightWallCm <= STAGE1_FUNNEL_WIDTH_CM;
}

// Stage 1 only has to get here: both funnel walls, or anything close ahead.
bool approachDone(const SensorData &d) {
  return funnelWallsInRange(d) || diagWithin(d, STAGE1_DIAG_STOP_CM) ||
         frontWithin(d, STAGE1_WALL_TARGET_CM);
}

// The left wall ends at the funnel exit while the right one goes on. The wide
// mouth also loses the left laser, so the exit only counts once it closed in.
bool funnelExit(const SensorData &d, unsigned long now) {
  if (d.leftWallValid && d.rightWallValid &&
      d.leftWallCm + d.rightWallCm <= FUNNEL_NARROW_CM) narrowSeen = true;
  if (!narrowSeen || d.leftWallValid || !d.rightWallValid) {
    exitSinceMs = now;
    return false;
  }
  return now - exitSinceMs >= FUNNEL_EXIT_MS;
}

// The front reads a funnel wall when the robot points at it, so only a wall
// ahead at the exit width counts.
bool cornerAhead(const SensorData &d) {
  return narrowSeen && d.leftWallValid && d.rightWallValid &&
         d.leftWallCm + d.rightWallCm <= FUNNEL_EXIT_WIDTH_CM &&
         d.frontValid && d.frontCm <= FUNNEL_FRONT_END_CM;
}

bool funnelTimeUp(unsigned long now) {
  funnelDrivenMs += now - lastRunMs;
  lastRunMs = now;
  return funnelDrivenMs >= FUNNEL_MAX_MS;
}

// The part of the rate beyond what the narrowing alone gives.
float turnRateCmS() {
  const float rate = funnelRateCmS();
  if (fabs(rate) <= FUNNEL_RATE_DEADBAND_CMS) return 0.0f;
  return rate > 0.0f ? rate - FUNNEL_RATE_DEADBAND_CMS : rate + FUNNEL_RATE_DEADBAND_CMS;
}

// Positive offset means nearer the right wall, and positive steer goes left.
// The operator aimed it at the exit: centre only near a wall, and steer on the
// heading only when it really turns.
int funnelSteer(const SensorData &d) {
  if (diagWithin(d, FUNNEL_DIAG_CM)) return FUNNEL_DIAG_STEER;
  const float offset = funnelOffsetCm();
  const bool near = funnelNearestCm() < FUNNEL_NEAR_CM;
  // Angled at a wall, that laser glances off and gets no return: not open space.
  const bool bothSeen = d.leftWallValid && d.rightWallValid;
  const float far = bothSeen
      ? constrain(FUNNEL_KP_FAR * offset, -(float)FUNNEL_FAR_MAX_STEER, (float)FUNNEL_FAR_MAX_STEER) : 0.0f;
  const float p = fabs(offset) <= FUNNEL_DEADBAND_CM ? 0.0f : (near ? FUNNEL_KP * offset : far);
  return FUNNEL_STEER_TRIM +
         constrain((int)lround(p + FUNNEL_KD * turnRateCmS()), -FUNNEL_MAX_STEER, FUNNEL_MAX_STEER);
}

uint8_t leaveFunnel(const __FlashStringHelper *why) {
  Serial.print(F("FUNNEL2 ")); Serial.print(why); Serial.println(F(" -> STAGE 3"));
  return STAGE_WALL;
}

void logFunnel(const SensorData &d, int steer) {
  STAGE_LOG(
    Serial.print(F("FUNNEL2 L=")); Serial.print(d.leftWallValid ? d.leftWallCm : -1.0f, 1);
    Serial.print(F(" R=")); Serial.print(d.rightWallValid ? d.rightWallCm : -1.0f, 1);
    Serial.print(F(" rate=")); Serial.print(funnelRateCmS(), 1);
    Serial.print(F(" narrow=")); Serial.print(narrowSeen);
    Serial.print(F(" steer=")); Serial.println(steer));
}
} // namespace

void startApproach(unsigned long now) {
  approachStartMs = now;
}

// The operator aims the robot down the funnel; a missing front echo is normal here.
uint8_t runApproach(const SensorData &d, unsigned long now) {
  if (approachDone(d)) {
    Serial.println(F("ENTRY funnel reached -> STAGE 2"));
    return STAGE_FUNNEL;
  }
  if (now - approachStartMs >= STAGE1_MAX_MS) {
    Serial.println(F("ENTRY no funnel in time -> STOP"));
    return STAGE_NONE;
  }
  driveContinuous(STAGE1_APPROACH_PWM, STAGE1_STEER_TRIM, STAGE1_BIAS);
  return STAGE_OPEN;
}

void startFunnel(unsigned long now) {
  exitSinceMs = lastRunMs = now;
  funnelDrivenMs = 0;
  narrowSeen = false;
  resetFunnelHeading();
}

void resumeFunnel(unsigned long now) {
  exitSinceMs = lastRunMs = now;
  resetFunnelHeading();
}

uint8_t runFunnel(const SensorData &d, unsigned long now) {
  updateFunnelHeading(d, now);
  if (funnelExit(d, now)) return leaveFunnel(F("left wall gone"));
  if (cornerAhead(d)) return leaveFunnel(F("corner wall ahead"));
  if (funnelTimeUp(now)) return leaveFunnel(F("funnel time up"));
  const int steer = funnelSteer(d);
  driveContinuous(FUNNEL_PWM, steer, MOTION_STRAIGHT_BIAS);
  logFunnel(d, steer);
  return STAGE_FUNNEL;
}
