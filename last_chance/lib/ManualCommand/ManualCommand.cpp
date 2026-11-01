#include "ManualCommand.h"

#include <stdlib.h>
#include <string.h>

namespace {
const ManualCommand INVALID = {ManualCommandType::Invalid, 0, 0, 0};

int clampInt(long value, int limit) {
  if (value > limit) return limit;
  if (value < -limit) return -limit;
  return (int)value;
}

// Parse a signed decimal integer that fills [text, end); false otherwise.
bool parseInt(const char *text, const char *end, long &value) {
  if (text == end || end - text > 6) return false;
  char *stop = 0;
  value = strtol(text, &stop, 10);
  return stop == end;
}

ManualCommand parsePair(ManualCommandType type, const char *args, int maxSpeed, int maxSteer) {
  const char *comma = strchr(args, ',');
  if (!comma || strchr(comma + 1, ',')) return INVALID;
  long speed = 0, steer = 0;
  if (!parseInt(args, comma, speed) ||
      !parseInt(comma + 1, comma + 1 + strlen(comma + 1), steer)) return INVALID;
  ManualCommand cmd = {type, clampInt(speed, maxSpeed), clampInt(steer, maxSteer), 0};
  return cmd;
}

ManualCommand parseStart(const char *args) {
  long stage = 0;
  if (!parseInt(args, args + strlen(args), stage) || stage < 1 || stage > 9) return INVALID;
  ManualCommand cmd = {ManualCommandType::Start, 0, 0, (int)stage};
  return cmd;
}
} // namespace

ManualCommand parseManualCommand(const char *line, int maxSpeed, int maxSteer) {
  if (!line) return INVALID;
  if (!strncmp(line, "D,", 2)) return parsePair(ManualCommandType::Drive, line + 2, maxSpeed, maxSteer);
  if (!strncmp(line, "TRIM,", 5)) return parsePair(ManualCommandType::Trim, line + 5, maxSpeed, maxSteer);
  if (!strncmp(line, "START,", 6)) return parseStart(line + 6);
  ManualCommand cmd = INVALID;
  if (!strcmp(line, "STOP")) cmd.type = ManualCommandType::Stop;
  else if (!strcmp(line, "SAFETY,ON")) cmd.type = ManualCommandType::SafetyOn;
  else if (!strcmp(line, "SAFETY,OFF")) cmd.type = ManualCommandType::SafetyOff;
  else if (!strcmp(line, "INFO")) cmd.type = ManualCommandType::Info;
  return cmd;
}

bool frontBlocksForward(bool safetyOn, int speed, bool frontValid,
                        float frontCm, float stopCm) {
  return safetyOn && speed > 0 && frontValid && frontCm <= stopCm;
}

int trimmedSpeed(int speed, int trim, int minSpeed, int maxSpeed) {
  if (speed <= 0) return speed;
  const int trimmed = speed + trim;
  if (trimmed < minSpeed) return minSpeed;
  return trimmed > maxSpeed ? maxSpeed : trimmed;
}

int trimmedSteer(int steer, int trim, int maxSteer) {
  return clampInt((long)steer + trim, maxSteer);
}

bool watchdogExpired(unsigned long nowMs, unsigned long lastCommandMs,
                     unsigned long timeoutMs) {
  return nowMs - lastCommandMs >= timeoutMs;
}
