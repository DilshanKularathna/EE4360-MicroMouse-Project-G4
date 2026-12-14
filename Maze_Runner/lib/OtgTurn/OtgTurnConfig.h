#ifndef OTG_TURN_CONFIG_H
#define OTG_TURN_CONFIG_H

// --- Speed profile -------------------------------------------------------------------
// Which speed profile overrides the matching values below:
//   0  = only the values in this file (a copy of this file as it was: OtgTurnConfig.h.bak)
//   60 = OtgTurnConfig60.h (duty 60, copy of the 70 values, not tuned yet)
//   70 = OtgTurnConfig70.h (duty 70, worked 2026-12-04: 16.57 s; copy in OtgTurnConfig70.h.bak)
//   80 = OtgTurnConfig80.h (duty 80, first estimate)
// OTG_PROFILE sets otgDefaultParams(). otgProfileParams(70 / 80) gives either profile in any build
// (env:mission_run picks it with the DIP switch). The profile files' values all go through OtgParams.
#ifndef OTG_PROFILE
#define OTG_PROFILE 70
#endif
#if OTG_PROFILE == 60
#include "OtgTurnConfig60.h"
#elif OTG_PROFILE == 70
#include "OtgTurnConfig70.h"
#elif OTG_PROFILE == 80
#include "OtgTurnConfig80.h"
#endif

// ======================================================================================
// ON-THE-GO TURN (lib/OtgTurn): settings. Separate from include/config.h on purpose.
// Every value can be overridden with a build flag, e.g. -DOTG_CRUISE_DUTY=50
// (see the [env:otg_turn_*] entries in platformio.ini).
// Robot geometry, encoder scale, pins and FRONT_CENTER_CM are read from include/config.h
// (not changed).
//
// How the turn works (no stop):
//   1. cruise straight at OTG_CRUISE_DUTY: gyro holds the heading, side walls nudge the
//      heading target to keep the robot centred (same idea as the speed rows)
//   2. the turn starts when the axle is OTG_TURN_RADIUS_CM before the centre of the turn cell
//      (minus OTG_PIVOT_LEAD_CM). With a wall ahead the front sensor sets that point; without
//      one, the encoders do.
//   3. outer wheel = OTG_OUTER_DUTY; inner wheel follows the outer one at the ratio that gives
//      the radius (0 = stopped = pivot on the inner wheel)
//   4. when the gyro angle (plus rate x OTG_END_LEAD_S) reaches 90 deg: straight again, the
//      heading hold aims at the new heading and takes out what is left
//   5. the exit run stops when the dead-reckoned position is OTG_EXIT_CELLS cells past the turn cell
//
// Clearances (robot 21 cm over the tyres, corridor 24 cm): 1.5 cm a side. At the end of the turn
// the inner tyre is (1.5 - how early the turn started) from the inner wall/post, and the outer
// tyre is (1.5 - how late) from the front wall. So the start point must be right to about 1 cm.
// ======================================================================================

// --- Test layout (the robot starts in a cell with a wall behind it, facing the turn) ---
#ifndef OTG_DIR
#define OTG_DIR 1                 // +1 = right turn, -1 = left turn
#endif
#ifndef OTG_APPROACH_CELLS
#define OTG_APPROACH_CELLS 2      // cells from the start cell to the turn cell (2 = 3 cells in a row)
#endif
#ifndef OTG_EXIT_CELLS
#define OTG_EXIT_CELLS 2          // cells driven after the turn
#endif
#ifndef OTG_START_CENTRE
#define OTG_START_CENTRE 1        // 1 = centre on the back wall and a side wall before each run (no touch)
#endif

// --- Speeds (duty %) ---
#ifndef OTG_CRUISE_DUTY
#define OTG_CRUISE_DUTY 70.0f     // straight-line duty before the turn (35 = 28 cm/s, 50 = 43 cm/s)
#endif
#ifndef OTG_OUTER_DUTY
#define OTG_OUTER_DUTY OTG_CRUISE_DUTY   // outer wheel in the turn (tuning)
#endif

// --- Turn shape (tuning) ---
#ifndef OTG_TURN_RADIUS_CM
#define OTG_TURN_RADIUS_CM (WHEELBASE_CM * 0.5f)   // axle path radius: 9.25 = pivot on the inner wheel
#endif
#ifndef OTG_ARC_KP
#define OTG_ARC_KP 0.3f           // inner wheel duty % per tick it is behind the arc (radius > 9.25 only)
#endif
// Measured (speed test 2026-12-03): wheel speed cm/s = OTG_V_PER_DUTY * duty - OTG_V_OFFSET
#define OTG_V_PER_DUTY 1.05f
#define OTG_V_OFFSET   8.6f

// --- Where the turn starts / ends (tuning) ---
#ifndef OTG_PIVOT_LEAD_CM
#define OTG_PIVOT_LEAD_CM 0.0f    // start the turn this much earlier. Was 1.0: open-floor run ended
#endif                            // 1.2 cm toward the inner side, and in the maze the tyre hit the post
#ifndef OTG_PIVOT_LEAD_SKEW_CM
#define OTG_PIVOT_LEAD_SKEW_CM 0.0f   // route only: right turns start this much LATER, left turns this much
#endif                                // EARLIER (shifts every turn exit to the left). 0 = same for both
#ifndef OTG_PIVOT_YAW_COMP
#define OTG_PIVOT_YAW_COMP     0.0f   // route only: cm later per deg the robot is already rotated toward the
#endif                                // turn when it reaches the turn point (earlier if rotated the other
#ifndef OTG_PIVOT_YAW_COMP_MAX        // way). 0 = off
#define OTG_PIVOT_YAW_COMP_MAX 2.5f   // largest shift (cm)
#endif
#ifndef OTG_END_LEAD_S
#define OTG_END_LEAD_S 0.10f      // end the turn when yaw + rate * this reaches 90 deg
#endif

// --- Front wall sets the turn point (when there is a wall ahead of the turn cell) ---
#ifndef OTG_FRONT_TRIGGER
#define OTG_FRONT_TRIGGER 1
#endif
#define OTG_FRONT_USE_CM     35.0f   // readings below this are used
#define OTG_FRONT_CONFIRM_CM 2.0f    // two readings must place the wall this close together
#define OTG_FRONT_MAX_CORR   5.0f    // a wall moving the turn point more than this is not the turn cell's

// --- Side walls (centring during the approach and after the turn) ---
#ifndef OTG_WALL_YAW_GAIN
#define OTG_WALL_YAW_GAIN 1.5f       // degrees of heading offset per cm off centre
#endif
#ifndef OTG_WALL_YAW_MAX
#define OTG_WALL_YAW_MAX     6.0f
#endif
#ifndef OTG_WALL_YAW_KI
#define OTG_WALL_YAW_KI      1.0f    // deg/s per cm off centre: slowly corrects the gyro heading from the
#endif                               // walls (fixes gyro drift on long runs). 0 = off. 0.5 lagged in the
                                     // F4 (2026-12-04: robot ran against the wall, bias hit the 5 limit)
#define OTG_WALL_BIAS_MAX    8.0f    // largest heading correction it may build up (deg). Was 5
#define OTG_WALL_MAX_CM     5.5f    // side readings above this are not used for centring (centred = 3,
                                     // 1.5 cm off = 4.5; wall ends / posts read 7-11)
#ifndef OTG_CLOSE_WALL_CM
#define OTG_CLOSE_WALL_CM    1.5f    // closer than this: extra push away
#endif
#ifndef OTG_CLOSE_WALL_GAIN
#define OTG_CLOSE_WALL_GAIN  3.0f
#endif
#define OTG_SENSOR_MS        25      // one ultrasonic every 25 ms in turn (F, L, R), as StraightMove
#define OTG_EXIT_WALL_CM     6.0f    // after the turn, side walls are used only after this distance

// --- Start ramp and heading hold ---
#ifndef OTG_START_DUTY
#define OTG_START_DUTY 18.0f
#endif
#ifndef OTG_RAMP_MS
#define OTG_RAMP_MS 300.0f
#endif
#ifndef OTG_HEAD_KP
#define OTG_HEAD_KP 2.0f          // duty % per degree
#endif
#ifndef OTG_HEAD_KD
#define OTG_HEAD_KD 0.03f         // duty % per deg/s
#endif
#ifndef OTG_FF_STEER
#define OTG_FF_STEER 1.0f         // motor mismatch feedforward (+ = turn left)
#endif
#define OTG_CRUISE_STEER_MAX 8.0f

// --- After the turn ---
#ifndef OTG_EXIT_START_DUTY
#define OTG_EXIT_START_DUTY 28.0f       // duty just after the turn, then ramps up to cruise
#endif
#ifndef OTG_EXIT_RAMP_MS
#define OTG_EXIT_RAMP_MS 250.0f
#endif
#define OTG_EXIT_STEER_MAX 12.0f        // bigger than cruise: it finishes the last degrees of the turn
#define OTG_END_DUTY       17.0f        // duty at the stop point
#ifndef OTG_DECEL_CM
#define OTG_DECEL_CM       8.0f         // slow down over this distance before the stop point
#endif

// --- Safety ---
#define OTG_FRONT_ABORT_CM    3.0f      // front reading below this = stop
#define OTG_EXIT_MAX_YAW_ERR  20.0f     // after the turn: further than this off the new heading = stop
#define OTG_STALL_DUTY        20.0f     // a wheel driven at least this hard ...
#define OTG_STALL_CMS         2.0f      // ... but moving slower than this (cm/s) ...
#define OTG_STALL_MS          200       // ... for this long = caught on a wall, stop
#define OTG_TURN_TIMEOUT_MS   2500
#define OTG_TOTAL_TIMEOUT_MS  9000

// --- Teleplot: after each run, print the samples as Teleplot lines (>name:time_ms:value) ---
#ifndef OTG_TELEPLOT
#define OTG_TELEPLOT 0           // 1 = on (env:otg_straight has it on; set 1 here while tuning)
#endif

// --- Goal run with on-the-go turns (OtgRoute) ---
#define OTG_ROUTE_FRONT_USE_CM 60.0f    // front readings up to this fix the position (any wall the map
                                        // says is ahead; 2.5 cells)
#define OTG_ROUTE_FAR_CM       35.0f    // front readings above this ...
#define OTG_FRONT_MAX_CORR_FAR 3.0f     // ... may move the position by at most this (echo risk)
#define OTG_ROUTE_UNMAPPED_CM  30.0f    // "wall not in the map" stop: only readings closer than this
#define OTG_ROUTE_SAMPLE_MS    75      // log sample period (160 samples = the last 12 s)
#define OTG_LATERAL_MAX_CM     0.0f    // at each turn start the dead-reckoned sideways offset from the
                                        // leg centre line is clamped to this (corridor clearance)
#define OTG_ROUTE_TIMEOUT_MS   60000UL
#define OTG_MAX_TURNS          24       // turns (and legs - 1) a route may have; RAM: 37 bytes each

#endif // OTG_TURN_CONFIG_H
