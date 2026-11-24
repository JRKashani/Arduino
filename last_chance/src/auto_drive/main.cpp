// Auto drive: the navigation stages run on the robot while the PC streams live
// trims and can stop or take over (tools/manual_drive auto). Every sensor update
// is recorded as in the manual logger, plus the stage state.
#include <Arduino.h>
#include <ManualCommand.h>
#include "../DEFINE.h"
#include "../ImuCapsule.h"
#include "../MotionCapsule.h"
#include "../SensorsCapsule.h"
#include "../StageManager.h"
#include "../manual_drive/ManualDrive.h"
#include "../manual_drive/ManualLink.h"
#include "../manual_drive/SampleLog.h"
#include "AutoDrive.h"
#include "SelfStart.h"

namespace {
void printConfig(const __FlashStringHelper *name, float value, uint8_t digits) {
  Serial.print(F("CONFIG,")); Serial.print(name); Serial.print(',');
  Serial.println(value, digits);
}

void printInfo() {
  Serial.println(F("MANUAL,1,auto-1.0.0"));
  printConfig(F("DRIVE_SPEED"), DRIVE_SPEED, 0);
  printConfig(F("WALL_TARGET_MM"), RIGHT_WALL_FOLLOW_TARGET_MM, 0);
  printConfig(F("WALL_GAIN"), WALL_FOLLOW_GAIN, 4);
  printConfig(F("WALL_DERIV_GAIN"), WALL_FOLLOW_DERIV_GAIN, 4);
  printConfig(F("FRONT_STOP_CM"), FRONT_EMERGENCY_STOP_CM, 1);
  printConfig(F("WATCHDOG_MS"), MANUAL_WATCHDOG_MS, 0);
  printConfig(F("MAX_STAGE"), AUTO_MAX_STAGE, 0);
  Serial.print(F("FIELDS,")); Serial.print(SAMPLE_FIELDS);
  Serial.println(F(",stage,timed,trim_speed,trim_steer"));
  Serial.println(F("READY"));
}

void onLine(const char *line) {
  cancelSelfStart();
  const ManualCommand cmd = parseManualCommand(line, MANUAL_MAX_SPEED, MANUAL_MAX_STEER);
  if (cmd.type == ManualCommandType::Info) printInfo();
  else if (cmd.type == ManualCommandType::Invalid) Serial.println(F("ERROR,COMMAND"));
  else handleAutoCommand(cmd);
}

ManualDriveStatus appliedStatus() {
  if (!stageRunning()) return manualDriveStatus();
  return {appliedSpeed(), appliedSteer(), false, true};
}

void printRecord() {
  printSampleBody(latestSensorData(), latestImuReading(), appliedStatus());
  Serial.print(','); Serial.print(currentStage());
  Serial.print(motionTimed() ? F(",1,") : F(",0,"));
  Serial.print(autoTrimSpeed()); Serial.print(',');
  Serial.println(autoTrimSteer());
}
} // namespace

void setup() {
  Serial.begin(115200);
  setupMotionCapsule(); // motors stopped before anything else
  armSelfStart();       // early, so a reset while booting cancels
  setupAutoDrive();
  Serial.println(F("BOOT,MANUAL,1"));
  setupSensors();
  setupImuCapsule();    // robot flat and still: zeroes roll/pitch
  printInfo();
}

void loop() {
  pollManualLink(onLine);
  updateSensors();
  if (selfStartDue(millis())) startSelfRun();
  updateAutoDrive(latestSensorData());
  runImuCapsule();
  printRecord();
}
