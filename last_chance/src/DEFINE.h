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
const int LIGHT_SENSOR_OFFSET = 190;              // right LDR reads about this much higher far from the light (manual runs)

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
const int STAGE1_STEER_TRIM = 2;                 // constant steer; positive = left. 0 drifted right, 3 a little left
const unsigned long STAGE1_MAX_MS = 15000UL;     // about 2.3 m; no funnel by then means stop
const float STAGE1_FUNNEL_WIDTH_CM = 85.0f;      // L + R: at the funnel; stray left spikes read 130+
const float STAGE1_DIAG_STOP_CM = 18.0f;         // front-right this close also ends it
// Stage 2: continuous funnel centering.
const int STAGE2_DRIVE_PWM = 50;
const int STAGE2_MIN_PWM = 30;                    // while steering hard
const float STAGE2_CENTER_KP = 0.5f;             // steer per cm of L - R
const float STAGE2_CENTER_KD = 2.5f;             // steer per cm/s of L - R; replay turned right 1.5 s sooner
const float STAGE2_RATE_MAX_CMPS = 30.0f;
const float STAGE2_DEADBAND_CM = 1.0f;
const int STAGE2_MAX_STEER = 25;                 // as Stage 3; 15 turned too wide
const float STAGE2_NARROW_WIDTH_CM = 70.0f;      // L + R: the wide mouth is past
const float STAGE2_SIDE_CAP_CM = 45.0f;          // farther or no return counts as this
const unsigned long STAGE2_BLIND_MAX_MS = 3000UL; // straight with neither side, then stop
// Funnel exit: left laser invalid this long with the right laser valid (8 manual runs).
const unsigned long FUNNEL_EXIT_CONFIRM_MS = 500UL;
const unsigned long ENTRY_MEASURE_SETTLE_MS = 700UL; // refill five front samples

// Stage 3
const int RIGHT_WALL_FOLLOW_TARGET_MM = 150; // 15 cm from robot center
const float WALL_FOLLOW_GAIN = 0.10;         // Kp: steer per mm of distance error
const int WALL_FOLLOW_MAX_STEER = 25;        // clamp on the total (P+D) steer = max turn sharpness
const float WALL_FOLLOW_DEADBAND_MM = 5.0;   // no P correction within this band (D still acts)
// Derivative term: damps the weave and acts as a heading proxy (approach rate).
const float WALL_FOLLOW_DERIV_GAIN = 0.30;   // Kd: steer per (mm/s); ~critical damping for Kp 0.10 (model: zeta~0.9)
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
// Outside corner: turn right until the right laser shows the robot is parallel
// to the next wall. No angle is assumed, so any corner up to about 135 deg works.
const uint8_t WALL_LOST_CONFIRM_COUNT = 3;       // consecutive far raw readings = wall ended
const unsigned long WALL_END_LEFT_HOLD_MS = 1200UL; // far time that counts during a left turn
const int WALL_END_RAW_MM = 500;                 // raw right laser beyond this is past the wall end
const int LASER_NO_TARGET_MM = 8000;             // 8190/8191 = no return, not a distance
const unsigned long WALL_INVALID_HOLD_MS = 800UL; // dropped readings tolerated before turning
const int CORNER_SPEED = 40;                     // arc around the wall end
const int CORNER_STEER = 11;                     // wide arc, about 30 cm radius (18 gave about 18 cm)
const int CORNER_PIVOT_STEER = 20;               // on the spot; +-20 at speed 0 rotates (logs)
constexpr float CORNER_PIVOT_FRONT_CM = 35.0f;   // pivot at/below this, from robot center
const float CORNER_DIAG_TARGET_CM = 40.0f;       // front-right range the arc holds; closer steers left
const float CORNER_DIAG_GAIN = 1.5f;             // steer per cm of front-right range error
const float CORNER_REACQUIRE_CM = 50.0f;         // the next wall counts only at/below this
const float CORNER_PARALLEL_RISE_CM = 1.5f;      // rise above the minimum that means parallel
const unsigned long CORNER_TIMEOUT_MS = 8000UL;  // no wall by then: stop
// Inside corner anticipation: steer away as a wall closes in ahead.
// front: center-relative nose distance. r45: raw slant of the right-45 sensor;
// on a straight wall at 30 cm it reads ~(30-5.5)*sqrt(2) = ~35 cm.
const float CORNER_FRONT_START_CM = 60.0f; // start steering away below this
const float CORNER_FRONT_FULL_CM = 30.0f;  // full corner steer at/below this
// A straight wall at the target reads target * 1.41 on the 45 deg sensor; start just inside that.
// At 28 fixed, a 15 cm target held the robot away from the wall and spun Stage 2.
const float CORNER_R45_START_CM = RIGHT_WALL_FOLLOW_TARGET_MM / 10.0f * 1.41f - 3.0f; // 18 at 15 cm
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
const float RECOVERY_TREND_TAU_S = 1.0f;         // recent-steer memory
const float RECOVERY_TREND_STEER = 5.0f;         // steered harder than this one way: turn the other way

// Manual drive logger (env:manual_drive): PC-led driving while recording.
const int MANUAL_MAX_SPEED = 120;                // |speed| accepted from the PC
const int MANUAL_MAX_STEER = 80;                 // |steer| accepted from the PC
const unsigned long MANUAL_WATCHDOG_MS = 600UL;  // stop if the PC goes silent

// Auto drive (env:auto_drive): stages with live PC overrides.
const int AUTO_MAX_SPEED = 100;                  // speed cap with trim applied
const int AUTO_MAX_STAGE = 5;                    // highest implemented stage

// Stage 4
const float TILT_TOLERANCE_DEG = 5.0;            // below this counts as flat
const float ROLL_CORRECTION_GAIN = 1.0;          // steer per degree, as the manual runs
const int STAGE4_CLIMB_SPEED = 50;
const unsigned long FLAT_DURATION_REQUIRED_MS = 3000UL; // flat legs inside last about 2 s
const float WADI_ROLL_TAU_S = 0.4f;              // roll low-pass
const float WADI_ENTRY_TILT_DEG = 6.0f;          // flat floor peaks under 5 filtered
const unsigned long WADI_TILT_CONFIRM_MS = 300UL;
const float WADI_ROLL_DEADBAND_DEG = 2.0f;
const int WADI_MAX_STEER = 18;
const unsigned long WADI_TIMEOUT_MS = 40000UL;
const int WADI_ENTRY_STEER = -5;                 // gentle right, wall end to first slope (about 8 deg/s)
const unsigned long WADI_APPROACH_MAX_MS = 8000UL; // no slope by then: stop
// Stage 3 course order: inner corners, then the wall end is the wadi, not a corner.
const bool STAGE3_COUNT_CORNERS = false;         // off: wide corners, and tilt alone finds the wadi
const uint8_t STAGE3_INNER_CORNERS_BEFORE_WADI = 1;
const uint8_t STAGE3_OUTER_CORNERS_BEFORE_WADI = 0; // wall ends taken as corners first
// Stage 3 starts angled at the funnel exit, the right wall far: that is not a wall end.
const float STAGE3_ACQUIRE_CM = 35.0f;            // right wall this close: wall found, wall ends count
const unsigned long STAGE3_ACQUIRE_MAX_MS = 3000UL; // or after this long
const float STAGE3_ACQUIRE_ERR_MM = 100.0f;       // until then a far or missing wall steers like this error
const unsigned long STAGE3_INNER_CORNER_GAP_MS = 4000UL; // detections closer than this are one corner

// Stage 5
// A lit room puts both LDRs at 780-980 of 1023 and the lamp adds only about 10%,
// and their mismatch changes with the light. So Stage 5 first pivots to find the
// brightest heading and takes L - R there as the balance.
const int LIGHT_DIFFERENCE_TOLERANCE = 80;        // around the balance found by the sweep
const int LIGHT_SCAN_STEER = 20;                  // pivot, about 35 deg/s
const unsigned long LIGHT_SCAN_HALF_MS = 1700UL;  // about 60 deg each side
const float LIGHT_PEAK_MARGIN = 0.15f;            // back at the peak within this share of the swept range
const int LIGHT_SCAN_MIN_RANGE = 30;              // less contrast than this: no lamp found, use LIGHT_SENSOR_OFFSET
const float LIGHT_STOP_DISTANCE_CM = 12.0;
const float LIGHT_STEER_GAIN = 0.04f;            // steer per ADC count beyond the tolerance
const int LIGHT_MAX_STEER = 15;
const int LIGHT_SPEED = 40;
const float LIGHT_STOP_FRONT_CM = LIGHT_STOP_DISTANCE_CM + ULTRASONIC_FRONT_FORWARD_OFFSET_CM; // from center
const float LIGHT_STOP_DIAG_CM = 10.0f;
const unsigned long LIGHT_TIMEOUT_MS = 30000UL;  // sweep included

#endif
