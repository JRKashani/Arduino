#include "AutoDrive.h"
#include "../DEFINE.h"
#include "../MotionCapsule.h"
#include "../StageManager.h"
#include "../manual_drive/ManualDrive.h"
#include "StageLeds.h"

namespace {
int trimSpeed = 0, trimSteer = 0;
unsigned long lastHeardMs = 0;
bool selfRun = false;   // started by reset, no PC to keep it alive
uint8_t reportedStage = STAGE_NONE;

void event(const __FlashStringHelper *name) {
  Serial.print(F("EVT,")); Serial.print(millis());
  Serial.print(','); Serial.println(name);
}

void clearTrim() { trimSpeed = trimSteer = 0; }

void applyTrim(int &speed, int &steer) {
  speed = trimmedSpeed(speed, trimSpeed, WALL_FOLLOW_MIN_SPEED, AUTO_MAX_SPEED);
  steer = trimmedSteer(steer, trimSteer, MANUAL_MAX_STEER);
}

void startAutoStage(int stage) {
  if (stage > AUTO_MAX_STAGE) { Serial.println(F("ERROR,STAGE")); return; }
  handleManualCommand({ManualCommandType::Stop, 0, 0, 0});
  clearTrim();
  startStage((uint8_t)stage);
  setStageSensorLogging(false); // S records carry the sensors
}

void checkWatchdog() {
  if (selfRun) return;
  if (!watchdogExpired(millis(), lastHeardMs, MANUAL_WATCHDOG_MS)) return;
  stopStage();
  event(F("WATCHDOG_STOP"));
}

void reportStage() {
  const uint8_t stage = currentStage();
  if (stage == reportedStage) return;
  reportedStage = stage;
  signalStage(stage, millis());
  if (stage == STAGE_NONE) clearTrim();
  Serial.print(F("EVT,")); Serial.print(millis());
  Serial.print(F(",STAGE_")); Serial.println(stage);
}
} // namespace

void setupAutoDrive() {
  setupManualDrive();
  setDriveAdjust(applyTrim);
}

void startSelfRun() {
  event(F("SELF_START"));
  startAutoStage(STAGE_OPEN);
  selfRun = true;
}

void handleAutoCommand(const ManualCommand &cmd) {
  lastHeardMs = millis();
  selfRun = false;
  switch (cmd.type) {
    case ManualCommandType::Start: startAutoStage(cmd.stage); break;
    case ManualCommandType::Trim:
      if (stageRunning()) { trimSpeed = cmd.speed; trimSteer = cmd.steer; }
      break;
    case ManualCommandType::Drive:
      if (!stageRunning()) handleManualCommand(cmd);
      break;
    case ManualCommandType::Stop:
      stopStage();
      clearTrim();
      handleManualCommand(cmd);
      break;
    default: handleManualCommand(cmd); break;
  }
}

void updateAutoDrive(const SensorData &d) {
  if (stageRunning()) checkWatchdog();
  if (stageRunning()) runStageManager();
  else updateManualDrive(d);
  runMotionCapsule();
  reportStage();
  updateStageLeds(millis());
}

int autoTrimSpeed() { return trimSpeed; }
int autoTrimSteer() { return trimSteer; }
