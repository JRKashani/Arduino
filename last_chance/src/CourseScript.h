#ifndef COURSE_SCRIPT_H
#define COURSE_SCRIPT_H

// The course, as a script. Everything here is a fixed fact of the course,
// taken from the manual full runs (manual_sessions/20261101T10*) and the full
// auto runs (auto_sessions/20261103T11*). Only the length of Stage 1 and the
// room light change between runs, so each stage plays its part of the script
// and uses the sensors mainly to see where a step ends. Times are at the
// speeds given here; change a speed and its times with it.

#include "DEFINE.h"

// Stage 2: the funnel. Stage 1 arrives aimed down it, so this only has to keep
// going: about 60-95 cm long, L + R narrows to 33-46 cm at the exit, and the
// left wall closes in faster than the right. The inner-corner wall comes 2-2.6 s
// past the exit (12 full manual runs, 2026-11-01 and 11-10).
// 2026-11-24 auto runs: P 0.3 with max 8 let it drive into the left wall in 4
// of 7 runs; L - R was already falling 5-13 cm/s, so the rate (heading) steers too.
// Stage 1 still drifted slightly right in all 5 evening runs (user: no more than
// about 5% more); trim 3 drifted left, so the finer wheel bias moves instead:
// +1 bias is about a quarter of a trim step.
const int STAGE1_BIAS = MOTION_STRAIGHT_BIAS + 2; // +1 still drifted right (user, evening runs)
const int FUNNEL_PWM = 50;
const int FUNNEL_STEER_TRIM = STAGE1_STEER_TRIM;
// 2026-12-15, 7 untethered runs (user): once the recovery did not fire and the
// robot's corner hit the wall; the route fixing outside a recovery must turn
// harder. Was KP 0.5, KP_FAR 0.2 (max 5), KD 1.0, max 15.
const float FUNNEL_KP = 0.8f;                 // steer per cm of L - R, with a wall within FUNNEL_NEAR_CM
const float FUNNEL_KP_FAR = 0.3f;             // gentle centring otherwise (user: it must centre)
const int FUNNEL_FAR_MAX_STEER = 7;
const float FUNNEL_KD = 1.5f;                 // steer per cm/s of L - R change
const float FUNNEL_DEADBAND_CM = 3.0f;        // on the offset only
const int FUNNEL_MAX_STEER = 22;              // about 45 deg/s
const unsigned long FUNNEL_RATE_INTERVAL_MS = 150UL;
const float FUNNEL_RATE_ALPHA = 0.4f;         // low-pass per rate step
const float FUNNEL_RATE_MAX_CMS = 30.0f;      // one glancing reading cannot spin it
const float FUNNEL_RECOVERY_RATE_CMS = 2.0f;  // recovery turns away from the side it was closing on
// 2026-12-13 run 1: the nose came to 9-11 cm of the left wall, readings flickered
// across the 20 cm line, the 0.2 s confirmation never held: no reverse, a hit.
const float FUNNEL_FRONT_STOP_CM = 25.0f;     // from center, about 15 from the nose
// Fourth session: aimed at the exit, the narrowing alone (R 36 -> 23 with L capped)
// steered it +16 into the left wall. The operator's aim holds unless a wall is near
// or the robot really turns: narrowing changes L - R by up to about 6 cm/s.
// Sixth session: at the exit (33-46 cm wide) 20 cm is just centred, so it steered
// 10-13 for 2 s and left the funnel 30-50 deg off; the walls came no closer than 14.
const float FUNNEL_NEAR_CM = 15.0f;          // strong centring with a wall this close (13 before 2026-12-15)
const float FUNNEL_RATE_DEADBAND_CMS = 6.0f;
const float FUNNEL_SIDE_CAP_CM = 60.0f;       // farther or no return counts as this; 40 hid the left wall at the mouth
const float FUNNEL_DIAG_CM = 11.0f;           // front-right this close: steer off the wall. Manual runs read 12.5-15 near the exit
const int FUNNEL_DIAG_STEER = 22;             // left, away from it (15 before 2026-12-15)
const float FUNNEL_NARROW_CM = 70.0f;         // L + R: the wide mouth is past
const float FUNNEL_FRONT_END_CM = 40.0f;      // the inner-corner wall ahead: Stage 3 turns there
const float FUNNEL_EXIT_WIDTH_CM = 50.0f;     // L + R: only at the exit; at 67-72 the front saw a funnel wall
const unsigned long FUNNEL_EXIT_MS = 200UL;   // left gone this long with the right valid; 500 was about 20 cm late (user)
const unsigned long FUNNEL_MAX_MS = 9000UL;   // driving time, recoveries excluded; manual 3.3-8.5 s

// Stage 3: from the funnel exit the right wall runs into one inner corner (about
// 90 deg left, front falls to 28 cm), then 60-90 cm of straight wall to its end.
// The first wall end after the corner is the wadi, never a corner to go round.
const float WALL_LOST_ERR_MM = 100.0f;        // a far or missing wall steers like this error
const float WALL_ACQUIRE_CM = 35.0f;          // until the wall reads this close, errors are capped too
const unsigned long WALL_ARM_MIN_MS = 4000UL; // wall ends ignored before this
const unsigned long WALL_CORNER_QUIET_MS = 1500UL; // and until corner steering has been off this long
const unsigned long WALL_ARM_MAX_MS = 13000UL;     // armed by now anyway; 10 s fired at the corner of a slow run
const unsigned long WALL_MAX_MS = 25000UL;    // no wall end by then: head for the wadi anyway
// 2026-11-24: at the inner corner the front echo came and went; in each gap the
// PD steered -20 to -25 back into the corner, three recoveries, stop.
const unsigned long WALL_CORNER_HOLD_MS = 800UL; // keep the corner turn through front dropouts
// 2026-12-13: in all 4 corner passes the front echo dropped out, the hold ran
// out with front-right still at 14-16 cm, and the PD (R swept out to 24-27)
// steered -12..-15 back into the corner: front-right 3.5-5, two hits.
// Holding the full corner turn then over-turned it (untethered runs): now it only
// stops the PD from steering toward the wall; the diagonal guard steers away.
const float WALL_CORNER_DIAG_HOLD_CM = 20.0f; // front lost and front-right this close: still in the corner
// User, same runs: straight after each reverse it turned right, into the wall
// (R 29-30 for a 15 cm target gave -18 to -24).
const unsigned long WALL_RESUME_NO_RIGHT_MS = 1500UL; // after a recovery: straight or left only
// Fourth session: partial corner turns (front 44-48) armed it before the real
// inner corner (front 27-35 in every log); it then steered -11 to -16 and still
// drifted out to 21-23 cm; at the wall end it chased the wall round its end.
const float WALL_INNER_FRONT_CM = 35.0f;      // the inner corner: front at least this close
const float WALL_KI = 0.07f;                  // steer per mm*s of error: learns the drift
const float WALL_I_MAX = 6.0f;               // 10 wound up at once from a 15 cm start error
const float WALL_I_BAND_MM = 40.0f;          // learn only this close to the line
const float WALL_ERR_CAP_MM = 80.0f;         // larger errors steer like this: no +-25 swings
const float WALL_ARMED_ERR_CAP_MM = 60.0f;    // once armed, a wall falling away is not chased
// Fifth session: the cap alone still steered -20 to -25 as the wall fell away
// (D and I terms), then the mouth -10: about 70 deg right, both hand-overs failed.
const int WALL_ARMED_MAX_IN_STEER = 6;        // armed, wall falling away: at most this much toward it
// Ninth session: every Stage 3 reverse (10 of 10) came from front-right <= 10 cm
// at the 12 cm target, never from the front. Front-right now steers away instead;
// only the front stop reverses in Stage 3 (the user: no back and forth).
const float WALL_DIAG_GUARD_START_CM = 13.0f; // front-right this close: start steering away
const float WALL_DIAG_GUARD_FULL_CM = 7.0f;
const int WALL_DIAG_GUARD_STEER = 15;

// Stage 4: the wadi mouth is 30-45 deg right of the wall end, the slopes
// zigzag, and crossing them takes 11-16 s at speed 50 from the first slope.
// Flat legs inside last up to 2 s; the last slope ends 12.8-18.8 s in (auto).
const int WADI_SPEED = 50;
// 2026-11-24: with -5 (plus a left turn at the wall end) both auto runs drove
// straight up a side slope 3.2 s in, pitch -15 for 4 s and roll only -3 to -5.
const int WADI_MOUTH_STEER = -10;             // about 30 deg right over the mouth time
const unsigned long WADI_MOUTH_MS = 1500UL;
const unsigned long WADI_FIND_MAX_MS = 6000UL; // no slope by then: steer on roll anyway
// 2026-12-13 evening, 5 runs: every one ended at exactly 10.0 s (user: too early),
// twice with the tilt already rising onto the next slope (roll 5, pitch -5).
const unsigned long WADI_MIN_MS = 12500UL;    // from the first slope, before flat can end it
const unsigned long WADI_FLAT_END_MS = 2000UL;
const unsigned long WADI_MAX_MS = 25000UL;    // from the first slope, then Stage 5 anyway
// User rule: on a bank it steers off it; back on the flat it steers back the other
// way until that turn is undone (steer x seconds, about 2 deg each).
// 2026-11-24 second session: 10 was too gentle (user: sharper on the flat), and
// on a bank met head-on (pitch -13, roll -4 to -6) roll steering was too slow.
const int WADI_UNWIND_STEER = 14;              // 20 was too strong (user, third session)
const float WADI_UNWIND_FRACTION = 0.5f;      // of the bank turn to undo; all of it zigzagged bank to bank
const float WADI_TURN_MAX = 30.0f;            // steer x s remembered, about 60 deg
const float WADI_CLIMB_PITCH_DEG = 8.0f;      // climbing a bank: full steer to the low side
// Fourth session run 3: ln(L/R) was -0.25 at the first slope, slid to -1.77 while
// stuck on the right bank (turned well left), and the unwind only got it back to
// -0.7. On the flat it now steers back to the first-slope reading instead.
// Fifth session (user): turning toward the light was the right way, also on the
// first climb. Stage 4 steers on the light bearing (LightRef) on the flat, and
// toward it when climbing; no slope phases, it steers from the start.
const float WADI_LIGHT_GAIN = 6.0f;           // steer per unit of light bearing, on the flat
const int WADI_LIGHT_MAX_STEER = 8;           // gentle: 14 helped it zigzag across the flat
// On a bank the pitch is the heading against the slope (negative = nose up). Roll
// alone kept full steer while it ran along the bank (pitch 0, roll 13) and turned
// it 120-150 deg, then across the flat to the other bank (sixth session).
// 2026-12-13: at roll 12-13, nose level, 8 gave steer 4-8 and it ran along the bank for 8 s.
// 2026-12-15 (user): after the pivot, steer on the IMU harder (were 11 and 1.5, max 15).
const float WADI_DOWNHILL_STEER = 14.0f;      // along the bank: drift down; 4 and 8 stayed on the bank
const float WADI_PITCH_GAIN = 2.0f;           // per degree: nose up turns away, nose down turns back
// Ninth session: roll +5..+6 with pitch 0 for 12 s (a mild tilt, not a bank) kept
// the bank steering at +8..+11: a full circle, and never flat enough to end.
const float WADI_BANK_ROLL_DEG = 7.0f;        // less roll (and not climbing) counts as flat
const float WADI_FLAT_TILT_DEG = 5.0f;        // tilt under this counts as flat for the end; 7 let 5-deg slopes count
const float WADI_HANDOVER_TILT_DEG = 3.5f;    // IMU check at the hand-over itself: Stage 5 starts only this flat
const float WADI_CLIMB_LIGHT_GAIN = 20.0f;    // climbing with little roll: toward the light
const float WADI_CLIMB_ROLL_DEG = 4.0f;       // climbing with more roll: full steer to the low side
// 2026-12-13: all 3 wadi entries met the right bank first (roll then went +7..+13).
// Met head-on (pitch -14, roll 0) the light was ahead (bearing -0.1, steer -2) and
// it drove straight up. Before any bank, a head-on climb turns left at least this.
const int WADI_FIRST_CLIMB_LEFT_STEER = 10;
// Untethered runs, 2026-12-13 (user): both runs climbed a bank and turned back too
// gently. Climbing (pitch past WADI_CLIMB_PITCH_DEG) now pivots in place.
const int WADI_PIVOT_STEER = 25;              // speed 0: wheels opposite; the sweep pivots at 20 on the flat
// 2026-12-13 evening: pivots ended on the nose coming down took 0.8-4.1 s, one
// spun 6.7 s and left out the wrong side. 2026-12-15 (user): the pivot was
// problematic; make it a fixed 135 deg, then steer on the IMU, harder.
// Turn rate about 2 deg/s per steer unit (MotorCalibration.h): 25 -> 50 deg/s.
const float WADI_PIVOT_DEG = 135.0f;
const unsigned long WADI_PIVOT_MS = (unsigned long)(1000.0f * WADI_PIVOT_DEG / (2.0f * WADI_PIVOT_STEER)); // 2.7 s
// Same runs: on the flat it steered to bearing 0 (-0.8..-2.1 read "light right"),
// and the Stage 5 scan then found the light at its far left edge in 4 of 5 runs.
const float WADI_LIGHT_AHEAD_BEARING = -0.8f; // the bearing with the light straight ahead (Stage 5 note)
// Once the time ran out on a slope and the Stage 5 sweep started inclined (user).
const unsigned long WADI_FLAT_GRACE_MS = 5000UL; // time up: wait this long more for flat
// The light bearing (LightRef): each LDR's darkest reading since Stage 3 is room light.
const float LIGHT_REF_SOFT = 10.0f;           // added to both, so near-dark readings stay calm
const float LIGHT_REF_ALPHA = 0.3f;           // low-pass per sample
const int LIGHT_REF_MIN_EXCESS = 40;          // light above room light, both LDRs, to steer by it

// Stage 5: from the wadi exit the light stands straight ahead, 85-110 cm away.
// The front sensor sees its base the whole way (manual: 90 cm down to 16).
// 2026-11-24: driving straight it passed the light with it on the right. The
// LDRs are unmatched (at rest the right reads 2-4x the left), but with the light
// ahead L/R was 0.8-1.0, and 0.1-0.3 with it off to the right; three runs at
// 0.65-0.9 still passed it on the right, so dead ahead is above that. Third
// session: gain 20 turned too little, ended with the light left at 1.0-2.5.
// Fourth session: it always started steering right (the right LDR is brighter in
// room light). Now a sweep aims it at the brightest direction (sum of both), and
// the ratio read there is "ahead".
const int LIGHT5_SWEEP_STEER = 20;            // pivot, about 2.2 s per 90 deg
const unsigned long LIGHT5_SWEEP_HALF_MS = 1800UL; // the first pivot right
// 2026-12-13 evening: the brightest was at the scan's left end in 4 of 5 runs.
const unsigned long LIGHT5_SCAN_MS = 4600UL;  // scan left: 1 s (about 40 deg) past straight-back-left of 3.6 s
const float LIGHT5_LDR_GAIN = 55.0f;          // steer per unit of light bearing; 40 corrected too late
const int LIGHT5_LDR_MAX_STEER = 25;
const int LIGHT5_PWM = 45;                    // about 11 cm/s
const int LIGHT5_STEER_TRIM = STAGE1_STEER_TRIM - 4; // 2, 1, 0 and -1 still ended left of the light (-1: hit it with the right corner)
// Untethered runs, 2026-12-13: both ended left of the light (user: weight the right LDR more).
const float LIGHT5_RIGHT_WEIGHT = 1.4f;       // gain on the right-hand side of the bearing error
const unsigned long LIGHT5_SCAN_LAG_MS = 150UL; // extra back pivot, about 6 deg right
const float LIGHT5_STOP_FRONT_CM = LIGHT_STOP_FRONT_CM; // 12 cm from the nose
const float LIGHT5_SIDE_GAP_CM = 20.0f;       // front-right this far under the front: not the target
const float LIGHT5_SIDE_CM = 25.0f;           // and this close: steer left past it
const int LIGHT5_SIDE_STEER = 10;
const float LIGHT5_CONTACT_CM = 6.0f;         // front-right this close: stop
const float LIGHT5_CLOSE_CM = 30.0f;          // front seen this close, then lost: at the light
// 2026-12-13 run 4: started 133 cm out after a bow, timed out 49 cm short (user: 30 cm).
const unsigned long LIGHT5_MAX_MS = 25000UL;  // about 275 cm; the front stop ends it normally
// Long back pivots (2.4 s) stopped short: the light read 3x stronger on the right
// after the aim, so the aim-relative drive held it left (runs 2, 3, 5).
const float LIGHT5_BACK_PEAK_FRACTION = 0.92f; // back pivot goes on while the sum is under this x the peak
const unsigned long LIGHT5_BACK_EXTRA_MAX_MS = 500UL; // at most this much more, about 20 deg

#endif  // COURSE_SCRIPT_H
