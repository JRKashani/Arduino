#ifndef DEFINE_H
#define DEFINE_H

#include <Arduino.h>

// Motor pins
const uint8_t LEFT_DIR_1 = 46;
const uint8_t LEFT_DIR_2 = 48;
const uint8_t LEFT_PWM = 44;
const uint8_t RIGHT_DIR_1 = 49;
const uint8_t RIGHT_DIR_2 = 47;
const uint8_t RIGHT_PWM = 45;

// Motor balance, calibration tables and the active motion profile.
#include "MotorCalibration.h"

// VL53L0X pins, addresses and validation
const uint8_t XSHUT_RIGHT_PIN = 22;
const uint8_t XSHUT_LEFT_PIN = 24;
const uint8_t LASER_RIGHT_ADDRESS = 0x30;
const uint8_t LASER_LEFT_ADDRESS = 0x31;
const int LASER_MAX_VALID_DISTANCE_MM = 2000;
const int LASER_WALL_GONE_THRESHOLD_MM = 700;
// Ranging profile used in the 2026-10-11 distance experiment (Pololu long-range
// settings). The correction below was fitted under this profile, so both lasers
// run it. Source: docs/distance-results-2026-10-11/comparison-calibrated-laser/.
const float LASER_SIGNAL_RATE_LIMIT_MCPS = 0.1f;
const uint8_t LASER_VCSEL_PRE_RANGE_PCLKS = 18;
const uint8_t LASER_VCSEL_FINAL_RANGE_PCLKS = 14;
const uint32_t LASER_TIMING_BUDGET_US = 33000UL;
// corrected_cm = scale * reported_cm + offset, measured from the sensor face.
// Fitted on the RIGHT laser over 20-170 cm (MAE 3.74 -> 0.45 cm; follow-up
// 2.45 -> 0.90 cm). Applied to the left laser too: same model, not measured.
const float LASER_DISTANCE_SCALE = 0.969241451f;
const float LASER_DISTANCE_OFFSET_CM = -0.699266228f;

// HC-SR04 pins, timing and calibration
const uint8_t ULTRASONIC_FRONT_TRIG_PIN = 43;
const uint8_t ULTRASONIC_FRONT_ECHO_PIN = 42;
const uint8_t ULTRASONIC_RIGHT_45_TRIG_PIN = 51;
const uint8_t ULTRASONIC_RIGHT_45_ECHO_PIN = 50;
// 12 ms covers the validated 180 cm (~10.4 ms echo) with margin; was 10 ms (~172 cm).
const unsigned long ULTRASONIC_ECHO_TIMEOUT_US = 12000UL;
const unsigned long ULTRASONIC_MIN_INTERVAL_MS = 60;
// corrected distance = measured distance * scale + offset (fitted 15-150 cm).
// Re-checked 2026-10-11 over 8-180 cm: 570 samples, MAE 0.51 cm, unchanged.
const float ULTRASONIC_DISTANCE_SCALE = 1.01535f;
const float ULTRASONIC_DISTANCE_OFFSET_CM = 0.70910f;

// Sensor mounting offsets from the robot center (= IMU location), in cm.
// The sensor layer applies these so downstream stage code works in
// center-relative distances; that is why wall/light targets can be expressed
// straight from the robot center (e.g. RIGHT_WALL_FOLLOW_TARGET_MM = 300 mm).
const float LASER_LATERAL_OFFSET_CM = 1.2f;             // each side laser sits 1.2 cm toward its wall
const float ULTRASONIC_FRONT_FORWARD_OFFSET_CM = 10.0f; // nose sensor is 10 cm ahead of center
// Telemetry (live sensor dashboard) print cadence.
const unsigned long SENSOR_TELEMETRY_INTERVAL_MS = 300UL;

// LDR pins and calibration offset
const uint8_t LDR_RIGHT_PIN = A3;
const uint8_t LDR_LEFT_PIN = A4;

// ADXL335 pins and empirical calibration weights passed to ADXL335_IMU.
// Each zero ratio is the axis voltage / 3.3 V rail at zero g.
// Each ratio-per-g is the change in that normalized ratio for one g.
const uint8_t ACCEL_X_PIN = A2;
const uint8_t ACCEL_Y_PIN = A1;
const uint8_t ACCEL_Z_PIN = A0;
const uint8_t ACCEL_REF_3V3_PIN = A5;
// Replacement sensor: provisional six-face calibration, validation skipped by user.
// Source and previous values: docs/imu-calibration-replacement-2026-10-11.md.
const float X_ZERO_RATIO = 0.49385493f;
const float Y_ZERO_RATIO = 0.50038849f;
const float Z_ZERO_RATIO = 0.49238816f;
const float X_RATIO_PER_G = 0.10187030f;
const float Y_RATIO_PER_G = 0.10271054f;
const float Z_RATIO_PER_G = 0.10215843f;
const int ACCEL_CALIBRATION_SAMPLES = 100;
const unsigned long ACCEL_CALIBRATION_SAMPLE_DELAY_MS = 10;
const unsigned long IMU_PRINT_INTERVAL_MS = 200UL;
const bool IMU_PRINT_ENABLED = false; // Keep sampling; quiet during motion tests.

// Status LEDs and driving speeds
const uint8_t LED_RED_PIN = 8;
const uint8_t LED_GREEN_PIN = 9;
const uint8_t LED_WHITE_PIN = 12;
const int DRIVE_SPEED = 50;

// Stage 1: drive straight until the funnel shows up.
constexpr float STAGE1_WALL_TARGET_CM = 30.0f; // anything this close ends it, from robot center
const int STAGE1_APPROACH_PWM = MOTION_PWM;
const int STAGE1_STEER_TRIM = 2;                 // constant steer; positive = left. 0 and 1 drifted right (11-24), 2 once left, 3 left
const unsigned long STAGE1_MAX_MS = 15000UL;     // about 2.3 m; no funnel by then means stop
const float STAGE1_FUNNEL_WIDTH_CM = 85.0f;      // L + R: at the funnel; stray left spikes read 130+
const float STAGE1_DIAG_STOP_CM = 18.0f;         // front-right this close also ends it
// Stages 2-5 follow the course script in CourseScript.h.

// Stage 3
const int RIGHT_WALL_FOLLOW_TARGET_MM = 120; // 12 cm from robot center; 15 kept it too far (user, 11-24)
const float WALL_FOLLOW_GAIN = 0.10;         // Kp: steer per mm of distance error
const int WALL_FOLLOW_MAX_STEER = 25;        // clamp on the total (P+D) steer = max turn sharpness
const float WALL_FOLLOW_DEADBAND_MM = 5.0;   // no P correction within this band (D still acts)
// Derivative term: damps the weave and acts as a heading proxy (approach rate).
const float WALL_FOLLOW_DERIV_GAIN = 0.15;   // Kd: steer per (mm/s); 0.30 swung +-25 on the course (11-24)
const unsigned long WALL_FOLLOW_DERIV_INTERVAL_MS = 100UL; // derivative recompute cadence (stable dt)
const float WALL_FOLLOW_DERIV_LPF_ALPHA = 0.4f; // dError low-pass (0..1, higher = less smoothing)
// Gain scheduling: Kp and Kd are tuned at DRIVE_SPEED and scale with DRIVE_SPEED / speed.
const float WALL_GAIN_SCALE_MIN = 0.5f;
const float WALL_GAIN_SCALE_MAX = 1.5f;
// Speed scheduling: DRIVE_SPEED when steering straight, down to this at max steer.
const int WALL_FOLLOW_MIN_SPEED = 30;
// Anti-chatter (robot physics, not track geometry):
// Lateral speed can never exceed forward speed, so larger dErr values are
// artefacts (e.g. the beam sweeping across a corner vertex while rotating).
// Cap = forward speed at DRIVE_SPEED from the calibration fit (~124 mm/s).
const float WALL_FOLLOW_DERR_MAX_MMPS =
    10.0f * (MOTOR_SPEED_SCALE_CM_PER_SECOND_PER_PWM * DRIVE_SPEED +
             MOTOR_SPEED_OFFSET_CM_PER_SECOND);
const float WALL_FOLLOW_STEER_SLEW_PER_S = 150.0f; // max steer change per second
// Steering dead zone: |steer| below ~5 barely turns the robot (friction/caster),
// seen as parallel travel at +-4 cm offset. Added only when correcting distance.
const int STEER_DEADZONE_COMP = 4;
// Wall end: the first one after the inner corner is the wadi mouth (CourseScript.h).
const uint8_t WALL_LOST_CONFIRM_COUNT = 3;       // consecutive far raw readings = wall ended
const unsigned long WALL_END_LEFT_HOLD_MS = 1200UL; // far time that counts during a left turn
const int WALL_END_RAW_MM = 500;                 // raw right laser beyond this is past the wall end
const int LASER_NO_TARGET_MM = 8000;             // 8190/8191 = no return, not a distance
const unsigned long WALL_INVALID_HOLD_MS = 800UL; // dropped readings tolerated before turning
// Inside corner anticipation: steer away as a wall closes in ahead.
// front: center-relative nose distance. r45: raw slant of the right-45 sensor;
// on a straight wall at 30 cm it reads ~(30-5.5)*sqrt(2) = ~35 cm.
const float CORNER_FRONT_START_CM = 45.0f; // start steering away below this; 60 turned it off the wall early (11-24)
const float CORNER_FRONT_FULL_CM = 28.0f;  // full corner steer at/below this
// A straight wall at the target reads target * 1.41 on the 45 deg sensor; start just inside that.
// At 28 fixed, a 15 cm target held the robot away from the wall and spun Stage 2.
const float CORNER_R45_START_CM = RIGHT_WALL_FOLLOW_TARGET_MM / 10.0f * 1.41f - 3.0f; // 14 at 12 cm
const float CORNER_R45_FULL_CM = CORNER_R45_START_CM - 8.0f;
const int CORNER_MAX_STEER = 25;           // away-steer magnitude at full

// Rate limit for stage decision logging (0 = log every loop iteration).
const unsigned long STAGE_LOG_INTERVAL_MS = 250UL;

// Safety stop (front obstacle) while a stage runs
constexpr float FRONT_EMERGENCY_STOP_CM = 20.0;
const float FRONT_EMERGENCY_CLEAR_CM = 30.0;

// Reverse recovery, Stages 2 and 3 only.
const float RECOVERY_DIAG_CM = 10.0f;            // front-right this close also counts
const float RECOVERY_LEFT_CM = 12.0f;            // left this close too: no sensor looks ahead-left
const unsigned long RECOVERY_HOLD_MS = 200UL;    // one bad reading must not start it
const int RECOVERY_SPEED = 45;
const unsigned long RECOVERY_BACK_MS = 1200UL;   // about 13 cm; no rear sensor
const int RECOVERY_TURN_STEER = 20;              // rotates on the spot at speed 0
const unsigned long RECOVERY_TURN_MS = 900UL;    // about 30 deg
const unsigned long RECOVERY_WINDOW_MS = 20000UL; // quiet this long clears the tries
const int RECOVERY_MAX_TRIES = 3;

// Manual drive logger (env:manual_drive): PC-led driving while recording.
const int MANUAL_MAX_SPEED = 120;                // |speed| accepted from the PC
const int MANUAL_MAX_STEER = 80;                 // |steer| accepted from the PC
const unsigned long MANUAL_WATCHDOG_MS = 600UL;  // stop if the PC goes silent

// Auto drive (env:auto_drive): stages with live PC overrides.
const int AUTO_MAX_SPEED = 100;                  // speed cap with trim applied
const int AUTO_MAX_STAGE = 5;                    // highest implemented stage
// Cable-free run: reset (or power-on), hands off, the course starts.
const unsigned long SELF_START_DELAY_MS = 3000UL; // countdown after boot
const int SELF_START_EEPROM_ADDR = 0;            // flag: a second reset cancels
const uint8_t SELF_START_FLAG = 0xA5;
const int SELF_START_STAMP_ADDR = 1;            // 4 bytes: build stamp last booted
const int SELF_START_READY_ADDR = 5;            // flag: a boot ran this long since the upload
const unsigned long SELF_START_SETTLE_MS = 5000UL; // the uploader's resets come sooner

// Stage 4
const float TILT_TOLERANCE_DEG = 5.0;            // below this counts as flat
const float ROLL_CORRECTION_GAIN = 1.5;          // steer per degree; 1.0 too weak, 1.8 zigzagged (11-24)
const float WADI_ROLL_TAU_S = 0.4f;              // roll low-pass
const float WADI_ENTRY_TILT_DEG = 6.0f;          // flat floor peaks under 5 filtered
const unsigned long WADI_TILT_CONFIRM_MS = 300UL;
const float WADI_ROLL_DEADBAND_DEG = 2.0f;
const int WADI_MAX_STEER = 20;                   // also the full steer when climbing (15 before 2026-12-15: harder on the IMU)

// Stage 5: stop this far from the light's pole, measured from the nose.
const float LIGHT_STOP_DISTANCE_CM = 12.0;
const float LIGHT_STOP_FRONT_CM = LIGHT_STOP_DISTANCE_CM + ULTRASONIC_FRONT_FORWARD_OFFSET_CM; // from center

#endif
