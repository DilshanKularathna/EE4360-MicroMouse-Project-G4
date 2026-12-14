#ifndef CONFIG_H
#define CONFIG_H

#include <Arduino.h>

// ======================================================================================
// ROBOT CONFIGURATION
//   0. Run profiles               which speed each mission_run DIP setting uses
//   1. Pins                      wiring, change only when the hardware changes
//   2. Calibration                measured values (encoders, wheels, sensors, motors)
//   3. Maze and wall detection    cell size, sensor geometry, wall / opening thresholds
//   4. Straight moves             speed rows (one per speed), distance PID, ramp, steering
//   5. Heading correction         from the side walls, after each straight move
//   6. Turns                      gyro turns on the spot
//   7. Centring and squaring      front-wall alignment, dead-end squaring
//   8. Mapping                    side readings while exploring
//   9. IR array                   line follower, special-cell marker, white goal cell
//  10. Directions
// Values marked "tuning" are the ones you adjust; the rest are measured or fixed.
// ======================================================================================


// ======================================================================================
// 0. RUN PROFILES (mission_run): which speed every run uses - all in this one block
// ======================================================================================
// The values themselves live in the straight-move rows (section 4, SPEED_*) and in the on-the-go
// turn profiles (lib/OtgTurn/OtgTurnConfig70.h = 70, OtgTurnConfig80.h = 80).
//
//   Run                    DIP            4x4              special cells           9x9
//   Mapping                1  SW1         explore          stop + centre           explore
//   Fast, stop-and-turn    2  SW2         stop-and-turn    stop + centre           stop-and-turn
//   Fast, on-the-go        5  SW1+SW3     on-the-go 70     stop + centre           on-the-go 70
//                          8  SW4         on-the-go 70     stop + centre, no side turns   on-the-go 70
//                          9  SW1+SW4     on-the-go 70     quick line + quick centring    on-the-go 70
//                          6  SW2+SW3     on-the-go 80     stop + centre           on-the-go 80
//   Flow (no stop)         10 SW2+SW4     on-the-go 70     rolls through           on-the-go 70
//                          3  SW1+SW2     on-the-go 80     rolls through           on-the-go 80
//                          4  SW3         on-the-go 60     rolls through           on-the-go 60
//                          12 SW3+SW4     on-the-go 60     rolls through, line 60/26     on-the-go 60
//
// Any of these can be set from platformio.ini (-DNAME=value).

// --- Mapping: straight-move row (duty 40) ---
#ifndef MAP_SPEED
#define MAP_SPEED             SPEED_MAP
#endif

// --- Fast run, stop-and-turn: straight-move row (duty 80). Also the 4x4 fallback when on-the-go
//     refuses the route, and the stop-and-turn speed runs of mission_full / mission_line_9x9 ---
#ifndef STOP_RUN_SPEED
#define STOP_RUN_SPEED        SPEED_FAST3
#endif

// --- Fast run, on-the-go turns, stops on the special cells ---
#ifndef OTG_RUN_PROFILE
#define OTG_RUN_PROFILE       70      // DIP 5, 8, 9
#endif
#ifndef OTG_RUN_PROFILE_FAST
#define OTG_RUN_PROFILE_FAST  80      // DIP 6
#endif

// --- Flow run: on-the-go, does not stop on the special cells (lib/Mission/MissionFlow.h) ---
#ifndef FLOW_RUN_PROFILE
#define FLOW_RUN_PROFILE      70      // DIP 10
#endif
#ifndef FLOW_RUN_PROFILE_FAST
#define FLOW_RUN_PROFILE_FAST 80      // DIP 3
#endif
#ifndef FLOW_RUN_PROFILE_SLOW
#define FLOW_RUN_PROFILE_SLOW 60      // DIP 4 (OtgTurnConfig60.h, copy of the 70 values, not tuned yet)
#endif
#ifndef FLOW_LINE_BASE_DUTY_SLOW
#define FLOW_LINE_BASE_DUTY_SLOW 60.0f // line duty with the line centred, DIP 12 (DIP 4 uses FLOW_LINE_BASE_DUTY)
#endif
#ifndef FLOW_LINE_CORNER_DUTY_SLOW
#define FLOW_LINE_CORNER_DUTY_SLOW 26.0f // line duty in the sharpest curves, DIP 12: LINE_CORNER_DUTY (30) x 60/70, same ratio to the base as DIP 4
#endif
#ifndef FLOW_LINE_BASE_DUTY
#define FLOW_LINE_BASE_DUTY   70.0f   // line duty with the line centred, both flow runs
#endif                                // (std LINE_BASE_DUTY 60; 70 ran fine in DIP 3 on 2026-12-12)

// --- Flow run with its own line settings, for tuning the line (DIP 7 = SW1+SW2+SW3) ---
// Same run as DIP 10, but the line uses these values (override them with -D flags in platformio.ini,
// env:mission_run), so nothing else is touched. The other DIP settings keep the values above.
#ifndef FLOW_TUNE_PROFILE
#define FLOW_TUNE_PROFILE          70      // on-the-go profile of the 9x9 part
#endif
#ifndef FLOW_TUNE_LINE_BASE_DUTY
#define FLOW_TUNE_LINE_BASE_DUTY   70.0f   // line duty with the line centred
#endif
#ifndef FLOW_TUNE_LINE_CORNER_DUTY
#define FLOW_TUNE_LINE_CORNER_DUTY 30.0f   // line duty in the sharpest curves
#endif
#ifndef FLOW_TUNE_LINE_SLOW_ERROR
#define FLOW_TUNE_LINE_SLOW_ERROR  3000    // |error| where the duty reaches the corner duty
#endif
#ifndef FLOW_TUNE_LINE_KP
#define FLOW_TUNE_LINE_KP          0.0098f // (= LINE_KP default)
#endif
#ifndef FLOW_TUNE_LINE_KD
#define FLOW_TUNE_LINE_KD          0.0208f // (= LINE_KD default)
#endif

// --- 4x4 part of the on-the-go and flow runs ---
#ifndef MISSION_OTG_4X4
#define MISSION_OTG_4X4          1    // 1 = on-the-go turns in the 4x4 too, 0 = 4x4 stop-and-turn (STOP_RUN_SPEED)
#endif
#ifndef MISSION_OTG_4X4_PROFILE
#define MISSION_OTG_4X4_PROFILE  0    // 0 = same profile as the 9x9, 70 or 80 = this one for the 4x4
#endif


// ======================================================================================
// 1. PINS
// ======================================================================================

// --- Motor driver (PWM) ---
#define PIN_RIGHT_RPWM        5 //4
#define PIN_RIGHT_LPWM        6
#define PIN_LEFT_RPWM       7 //9 //physical wiring color changed
#define PIN_LEFT_LPWM       8

// --- Wheel encoders ---
#define PIN_RIGHT_ENC_A       2
#define PIN_RIGHT_ENC_B       3
#define PIN_LEFT_ENC_A      18
#define PIN_LEFT_ENC_B      19

// --- Ultrasonic sensors ---
#define PIN_ULTRA_FRONT_TRIG       24 // Black wire - Echo, Blue - Trig
#define PIN_ULTRA_FRONT_ECHO       31
#define PIN_ULTRA_LEFT_TRIG       22
#define PIN_ULTRA_LEFT_ECHO       35
#define PIN_ULTRA_RIGHT_TRIG       26
#define PIN_ULTRA_RIGHT_ECHO       33

// --- IR sensor array ---
#define PIN_IR_EN            (-1)  // -1 = not on the Mega: the array EN is wired straight to 5V
const uint8_t IR_PINS[8] = {A7, A6, A5, A4, A3, A2, A1, A0};   // [0] = robot's right most, [7] = left most
#define NUM_IR_SENSORS       8

// --- Status LED (lib/StatusLed): blinks 3x at every special cell (4x4 exit, end cell, white goal) ---
// Wiring: pin -> 220 ohm resistor -> LED anode (long leg), LED cathode (short leg) -> GND.
#ifndef PIN_STATUS_LED
#define PIN_STATUS_LED       52
#endif

// --- 4-way DIP switch (mode select) ---
// Wiring: resistor from each pin to GND, other side of the switch to 5V -> ON reads HIGH.
// Never configure these pins as outputs.
const uint8_t DIP_PINS[4] = {48, 44, 46, 40};   // [0] = SW1 ... [3] = SW4
#define DIP_ON_LEVEL         HIGH


// ======================================================================================
// 2. CALIBRATION (measured)
// ======================================================================================

// --- Encoders and wheels (4x decoding) ---
#define ENCODER_COUNTS_PER_REV   897
#define WHEEL_DIAMETER_CM        6.43f
#define WHEELBASE_CM             18.5f        // centre to centre of the wheels (measured)
const float TICKS_PER_CELL_25CM  = 1134.0f;   // was 1111: drove 24.5 cm (rechecked 2026-11-26)
static const float CM_PER_COUNT = (3.14159f * WHEEL_DIAMETER_CM / ENCODER_COUNTS_PER_REV);

// --- Encoder ticks per turn (encoder-only turns without the gyro; safety limit with it) ---
const float TICKS_PER_90_DEG     = 478.0f;    // right turn
const float TICKS_PER_90_LEFT    = 526.0f;    // left turn
const float TICKS_PER_180_DEG    = 956.0f;    // provisional: 2 x 90 deg, not measured yet

// --- Motors ---
#define RIGHT_DUTY_TRIM          0.9768f
#define MIN_DUTY_LEFT            16           // lowest duty that still moves each wheel
#define MIN_DUTY_RIGHT           13

// --- Gyro ---
// Gyro scale: 5 full turns read 1747 deg instead of 1800 -> multiply by 1800/1747
#define GYRO_SCALE               1.030f
#define GYRO_MAX_RATE            700.0f       // deg/s; faster = a bad reading (turns reach ~300)
#define GYRO_FAIL_MIN_DEG        40.0f        // turn: the encoders say this far but...
#define GYRO_FAIL_FRACTION       0.4f         // ...the gyro saw less than this part of it -> gyro failed
#define HEADING_JUMP_MAX_DEG     45.0f        // heading error before a turn above this = the gyro yaw is wrong

// --- Ultrasonic correction: real_cm = (raw_cm - offset) / scale ---
#define ULTRA_FRONT_SCALE          0.928f
#define ULTRA_FRONT_OFFSET         2.34f
#define ULTRA_LEFT_SCALE           0.938f
#define ULTRA_LEFT_OFFSET          4.39f
#define ULTRA_RIGHT_SCALE          0.936f
#define ULTRA_RIGHT_OFFSET         4.35f   // was 4.72: centred robot read L=3.05 R=2.65 (2026-11-27)

// --- IR array (from ir_02.cpp 'c' command, pins A7..A0). Raw reads HIGH on black ---
// Note (2026-12-07): with WHITE_VALUES[0] = 805 sensor 0's threshold (913) sits above the black
// floor (~905), so it reads the floor as white and the end-cell skew is usually not measured.
// 740 was tried and reverted by the user.
// These are the DEFAULTS. A calibration made on the robot (mission firmware, DIP SW4: slide it by
// hand on battery) is saved in EEPROM at IR_CAL_ADDR and used instead (lineBegin()).
#define IR_CAL_ADDR        4000      // EEPROM: after the small-maze map slot (3584 + ~100)
#define IR_CAL_MS          8000      // hand-slide calibration time
#define IR_CAL_MIN_RANGE   150       // black - white below this = sensor not swept / bad: not saved
const int WHITE_VALUES[8] = {849, 801, 811, 806, 806, 814, 809, 858};
const int BLACK_VALUES[8] = {988, 983, 983, 983, 985, 983, 967, 987};


// ======================================================================================
// 3. MAZE AND WALL DETECTION
// ======================================================================================

// --- Geometry (measured) ---
#define CELL_SIZE_CM 25.0f
#define SIDE_SENSOR_AHEAD_CM 5.3f   // side sensors are this far in front of the wheel axle
#define TICKS_PER_CM (TICKS_PER_CELL_25CM / CELL_SIZE_CM)
#define EDGE_TO_CENTER_CM (CELL_SIZE_CM / 2.0f + SIDE_SENSOR_AHEAD_CM)   // drive after a side wall starts/ends

// --- Walls ---
#define WALL_THRESHOLD 9.0f      // side wall present if below this (walls read 0-8; 10-15 = posts/far walls)
#define FRONT_WALL_CM 15.0f      // front wall in this cell if F is below this (centred: 4.3, next cell: ~29)
#define FRONT_OBSTACLE FRONT_WALL_CM
#define WALL_CENTER_CM 3.0f      // side reading when centred in a cell (measured)

// --- Front wall distances ---
#define FRONT_CENTER_CM 2.3f     // front reading with the AXLE on the cell centre (measured)
#define FRONT_MARGIN_CM 1.0f     // extra gap kept from a front wall (0 = axle exactly on the centre)
#define FRONT_TARGET_CM (FRONT_CENTER_CM + FRONT_MARGIN_CM)
// A move slows down for a front wall: the front sensor shortens the move so the normal
// slow-down (decelCm) ends at FRONT_TARGET_CM.
#define FRONT_BRAKE_CM 20.0f     // used when the wall is closer than FRONT_TARGET_CM + this
#define FRONT_CONFIRM_CM 2.0f    // two readings in a row must place the wall this close together
#define FRONT_SLOW_CM 2.0f       // backup: with no confirmed wall, stop at once this far before the target


// ======================================================================================
// 4. STRAIGHT MOVES (lib/Motion/StraightMove)                                   tuning
// ======================================================================================

// --- Speed rows: one per speed ---
// Each row is tuned at its own topDuty. Tuning one row never changes another.
// Which row each mission_run run uses: section 0 (RUN PROFILES).
//   SPEED_EXPLORE: default between moves, and the tuning stages (tune3_gyro, tune4_walls)
//   SPEED_MAP:     mission mapping (MAP_SPEED)
//   SPEED_FAST2:   test row, env:maze_speed2 only
//   SPEED_FAST3:   stop-and-turn fast run (STOP_RUN_SPEED), tuned with tune3/4_*_speed3
// To try another speed in the maze_* test envs, add a row and set -DGOAL_RUN_SPEED to it.
struct SpeedProfile {
    float topDuty;       // duty % on straights
    float headingKp;     // duty % per degree of heading error (gyro)
    float headingKd;     // duty % per deg/s of turn rate (gyro): damps wobble, 0 = off
    float wallYawGain;   // degrees of heading offset per cm of wall error
    float maxWallYaw;    // limit on that offset (degrees)
    float ffHigh;        // feedforward steering at topDuty (+ = turn left)
    float ffLow;         // feedforward steering at MOVE_END_DUTY
    float rampMs;        // duty rises from MOVE_START_DUTY to topDuty in this time
    float decelCm;       // start slowing down this far before the target
    float steerMax;      // largest steering correction (duty %)
};
//                                  duty  hdgKp hdgKd wallGain wallMax ffHigh ffLow  ramp  decel steerMax
// Tuned 2026-11-30 with stages 3 + 4 (gains measured at duty 30, used at 35):
const SpeedProfile SPEED_EXPLORE = {35.0f, 2.0f, 0.0f,  1.5f,   10.0f,  1.0f, -1.5f, 150.0f, 5.0f, 5.0f};
// Mission mapping (4x4 + 9x9), a little faster than SPEED_EXPLORE: same gains, ramp and slow-down
// scaled with the speed (2026-12-08, NOT tuned yet). Back to 35: -DMAP_SPEED=SPEED_EXPLORE
const SpeedProfile SPEED_MAP     = {40.0f, 2.0f, 0.0f,  1.2f,    8.0f,  1.0f, -1.5f, 240.0f, 8.0f, 6.0f};
// NOT tuned yet - longer ramp/decel, softer wall steering. Goal run with it: env:maze_speed2.
const SpeedProfile SPEED_FAST2   = {70.0f, 2.0f, 0.04f, 0.6f,    5.0f,  1.0f, -1.5f, 500.0f, 16.0f, 9.0f};
// NOT tuned yet. Stop-and-turn fast run (STOP_RUN_SPEED); env:maze_speed3.
// Keep topDuty + steerMax <= 100, or the faster wheel clips at 100 and steering is lost.
const SpeedProfile SPEED_FAST3   = {80.0f, 2.0f, 0.05f, 1.0f,    4.5f,  2.5f, -1.5f, 800.0f, 22.0f, 10.0f};

// --- Speed profile shared by all rows: softer start and stop = smaller gyro spikes ---
#define MOVE_PROFILE     1       // 1 = on, 0 = old behaviour (full duty at once, slam stop)
#define MOVE_START_DUTY  18.0f   // first duty of the ramp (just above MIN_DUTY_LEFT so it moves)
#define MOVE_END_DUTY    17.0f   // duty reached at the target (low = little coasting)
#define MOVE_STEER_FRAC  0.3f    // steering limited to this fraction of the duty (no pivot at low speed)

// --- Distance PID (encoder ticks -> duty %), per wheel ---
#define MOVE_KP_L 4.0f
#define MOVE_KD_L 0.0f
#define MOVE_KI_L 0.0f
#define MOVE_KP_R 4.5f
#define MOVE_KD_R 0.0f
#define MOVE_KI_R 0.0f

// --- Steering without the gyro ---
#define WALL_STEER_GAIN 2.0f     // duty % per cm of side error (used without the gyro)
#define ENC_SYNC_KP 0.1f        // tuning stage 2: duty % per tick of left-right difference

// --- Wall safety ---
// Extra steering away from a wall closer than CLOSE_WALL_CM (deg per cm closer). 0 = off.
#ifndef CLOSE_WALL_GAIN
#define CLOSE_WALL_GAIN 3.0f
#endif
#define CLOSE_WALL_CM 1.5f

// --- Side-wall edges ---
#define EDGE_CORRECTION 0           // 1 = finish moves using side-wall edges (off: ultrasonic edges are +-5 cm)

// --- Move safety ---
// A move that times out or ends far off its heading means the robot is stuck or
// hit something. The map after that is wrong (9x9 run 2026-11-27 went on with a 29 deg error).
#define MOVE_MAX_YAW_DEV 20.0f


// ======================================================================================
// 5. HEADING CORRECTION FROM THE SIDE WALLS (lib/Motion/HeadingFix)              tuning
// ======================================================================================

// --- From the held centring angle (tried first) ---
#define HOLD_MIN_SAMPLES 5      // samples needed in one move (about 13 in a full move)
#define HOLD_START_CM    4.0f   // skip the start of the move (still settling after a turn)
#define HOLD_WIDTH_MIN   4.0f   // both walls: L+R must look like a real corridor (centred: about 6)
#define HOLD_WIDTH_MAX   9.0f
#define HOLD_ONE_MIN_CM  0.5f   // one wall: closer than this the reading is not trusted
#define HOLD_MAX_RATE    15.0f  // deg/s: skip samples while the robot is swinging
#define HOLD_GAIN        0.5f   // take out this fraction of the average each move
#define HOLD_MAX_FIX     3.0f   // max correction per move (deg)
#define HOLD_MIN_XVAR    4.0f   // cm^2: samples must spread along the move (about 7 cm) for the slope

// --- From the wall angle (only when the hold fix made no correction) ---
#define WALL_FIT_MIN_SAMPLES 6
#define WALL_FIT_MIN_SPAN_CM 10.0f   // the wall must be seen over at least this distance
#define WALL_FIT_MAX_ANGLE   12.0f   // a bigger measured angle = bad data, ignored
// Run 2026-11-27: one-wall fits were noisy (errors up to 10 deg, the robot drifted 5 deg
// between dead ends); fits with both walls agreeing were small and consistent (under 1 deg).
#define WALL_FIT_BOTH_ONLY   1       // 1 = correct only when walls on both sides agree
#define WALL_FIT_AGREE_DEG   2.0f    // both walls seen: they must agree this well
#define WALL_FIT_GAIN        0.3f    // take out this fraction of the error each move
#define WALL_FIT_MAX_FIX     2.0f    // max correction per move (deg)


// ======================================================================================
// 6. TURNS (gyro closed loop, lib/MotorDriver)                                   tuning
// ======================================================================================
#define TURN_SPEED               45           // top duty while turning
#define TURN_KP                  1.0f         // duty % per degree of error (autotuned)
#define TURN_MIN_DUTY            22           // lowest duty that still turns the robot
#define TURN_TOLERANCE_DEG       1.0f
#define TURN_BALANCE_GAIN        0.1f         // duty % per tick of left/right difference


// ======================================================================================
// 7. CENTRING AND SQUARING                                                       tuning
// ======================================================================================
#define FRONT_ALIGN_DUTY 20      // duty used to square up on a front wall

// Dead-end squaring: back gently into the wall behind, then drive to the cell centre
#define BUMP_DUTY 20             // reverse duty (low: the wheels must stall at the wall, not climb)
#define BUMP_MAX_CM 12.0f        // no wall met within this = give up (map was wrong)
#define BUMP_TO_CENTER_CM 6.0f   // back touching the wall -> axle on centre (env:deadend_test
                                 // 2026-11-27: 6.6, 6.2, 5.4; measured by hand: 6.0)


// ======================================================================================
// 8. MAPPING (lib/MazeRun/Explore)                                               tuning
// ======================================================================================
// A side reading from WALL_THRESHOLD up to this is unsure (robot off centre, wall seen at an
// angle, a post). Seen: walls 0-8.5, open sides 22+, one wrong "open" at 11.7.
#define SIDE_UNSURE_CM 18.0f

// --- Route time model (lib/Maze: goal-run route choice and when mapping can stop) ---
// The goal run takes the route with the lowest estimated time, not the fewest cells, and
// mapping stops once no unexplored cell can hold a faster route. Units: 10 ms.
// Measure with the per-move times the goal run prints (MazeNav driveRoute):
//   ROUTE_CELL_TIME   = straight time / cells, on long straights
//   ROUTE_TURN90_TIME = "prep+turn" time of a move with a 90 degree turn, plus the time a
//                       short straight loses to its ramp and stop (about straight(1) - cell)
// Starting values from the 2026-11 log: 11 cells + 7 turns in 29.9 s.
#define ROUTE_CELL_TIME     80    // 0.8 s per cell
#define ROUTE_TURN90_TIME   300   // 3.0 s per 90 degree turn (stop, sense, square, turn, restart)
#define ROUTE_TURN180_TIME  400   // 4.0 s per U-turn


// ======================================================================================
// 9. IR ARRAY: LINE FOLLOWER, SPECIAL-CELL MARKER, WHITE GOAL CELL (lib/LineFollower)  tuning
// ======================================================================================

// --- Line follower (algorithm from ir_02.cpp) ---
// Duty % (0-100) on the bare-metal 20 kHz PWM (setMotors), like every other motor speed.
// ir_02 was tuned on the 0-255 analogWrite scale (BASE 95 = 37 %, KP 0.025, KD 0.053); the gains
// below are those x 100/255, so the steering per unit of line error is unchanged.
#ifndef LINE_BASE_DUTY
#define LINE_BASE_DUTY       60.0f   // cruising duty % on the line
#endif
#ifndef LINE_MAX_DUTY
#define LINE_MAX_DUTY        85.0f   // each wheel limited to +-this duty % after the PID correction
#endif
#ifndef LINE_KP
#define LINE_KP              0.0098f
#endif
#ifndef LINE_KI
#define LINE_KI              0.000f
#endif
#ifndef LINE_KD
#define LINE_KD              0.0208f
#endif
// Slow down in curves: the base duty falls linearly from LINE_BASE_DUTY (line centred) to
// LINE_CORNER_DUTY (|error| >= LINE_SLOW_ERROR, error range 0..3500). Straights stay fast.
#ifndef LINE_CORNER_DUTY
#define LINE_CORNER_DUTY     30.0f
#endif
#ifndef LINE_SLOW_ERROR
#define LINE_SLOW_ERROR      3000
#endif
// Sharp corner (90 deg): once the line is lost, pivot towards the side it was last seen on
// (outer wheel forward, inner wheel backward) instead of arcing on at speed. The PID takes
// over again when the line is back within LINE_PIVOT_EXIT_ERROR of the centre.
#ifndef LINE_PIVOT_OUTER
#define LINE_PIVOT_OUTER     40.0f   // duty % outer wheel (forward)
#endif
#ifndef LINE_PIVOT_INNER
#define LINE_PIVOT_INNER     30.0f   // duty % inner wheel (backward; also brakes the robot)
#endif
#ifndef LINE_PIVOT_EXIT_ERROR
#define LINE_PIVOT_EXIT_ERROR 1500   // |error| below this = line found again (sensor 2..5)
#endif
// At the end of a pivot the robot is still spinning and swings past the line (run 2026-12-07:
// out to pos 5043). A short counter-rotation stops the spin before the PID takes over.
#ifndef LINE_PIVOT_BRAKE_MS
#define LINE_PIVOT_BRAKE_MS   40     // 0 = no brake
#endif
#ifndef LINE_PIVOT_BRAKE_DUTY
#define LINE_PIVOT_BRAKE_DUTY 30.0f  // duty % on both wheels, against the pivot
#endif
#ifndef LINE_SENSOR_EXPONENT
#define LINE_SENSOR_EXPONENT 2.5f
#endif
#ifndef LINE_LOST_SUM
#define LINE_LOST_SUM        200     // total normalised value below this = line lost
#endif
#define LINE_IS_WHITE        0       // 0 = black line on white (as tuned), 1 = white line on black

// --- White special cell (WhiteCell): the cell found becomes the goal in mapping ---
#define WHITE_CELL_SENSORS   6       // this many of 8 sensors white = white floor
#define WHITE_CELL_MOVE_CM   4.0f    // white seen this far in the 2nd half of a move = white cell
#define WHITE_CELL_FROM_CM   12.5f   // the 2nd half starts here (array is then over the next cell)
#define WHITE_CELL_READS     5       // readings on the cell centre; more than half white = white

// --- Marker cell + line mode ---
// Maze floor is black. Seen while driving, the special cell is: WHITE strip ~3.5 cm ->
// BLACK square ~12 cm -> WHITE strip ~3.5 cm -> small black part -> black line starts.
// Lengths are measured with the encoders.
#define MARKER_FULL_SENSORS  6      // this many sensors the same colour = a full-width band
#define MARKER_W_MIN_CM      2.0f    // white strip length limits (nominal 3.5 cm)
#define MARKER_W_MAX_CM      6.0f
#define MARKER_B_MIN_CM      8.5f    // black square limits (nominal 12; motors 11.5-11.6, hand 9.6-11.0; a false 5.3 was seen)
#define MARKER_B_MAX_CM      16.0f
#define MARKER_W2_CONFIRM_CM 1.5f    // second white strip seen this long = marker found
#define MARKER_FINISH_MAX_CM 30.0f   // a move ended mid-pattern: drive at most this far to finish it
#define SPECIAL_WHITE_MIN_CM 3      // method B check: white (cm) expected when driving into the special cell
#define LINE_SEARCH_DUTY     50      // duty % used to drive straight while looking for the line
#define LINE_SEARCH_MAX_CM   60.0f   // give up if no line is found within this distance
#define LINE_FOUND_CM        1.0f    // line pattern must last this long to count as found
#define LINE_END_SENSORS     6       // this many sensors black = back on the black maze floor
#define LINE_END_MAX_CONTRAST 60     // ...and max-min raw below this (floor 20-50; grey background + line 70-130)
#define LINE_END_ZONE_CM     3.0f    // ...for at least this distance = end of the line: stop following,
                                     // drive straight slowly over the end special cell
#define LINE_END_DUTY        50.0f   // duty % over the end special cell (encoder-synced straight drive)
// Centring on the end special cell (= 9x9 start cell, walls left and right only, no front/back wall):
// forward from the marker (middle of the black square = cell centre), sideways on the left wall.
#define IR_ARRAY_AHEAD_CM    10.5f   // IR sensor line (= robot front) is this far in front of the wheel axle (measured)
#define IR_ARRAY_WIDTH_CM    5.8f    // sensor 0 to sensor 7, centre to centre (measured)
// Skew: the angle the robot crossed the end special cell at, from when sensor 0 and sensor 7
// cross the same band edge: skew = atan((d0 - d7) / IR_ARRAY_WIDTH_CM), + = robot turned right.
#define SKEW_DEBOUNCE_CM     0.3f    // a sensor's new colour must last this far to count as an edge
#define SKEW_MATCH_CM        3.0f    // sensor 0 / sensor 7 crossings further apart are not the same edge (~27 deg)
#define SKEW_MIN_DEG         1.0f    // smaller skew: no correction turn
#define SKEW_MAX_DEG         8.0f    // larger skew: measurement not trusted, no correction turn
                                     // (robot enters nearly straight; was 20)
#define MARKER_CENTRE_OFFSET_CM 0.0f // cell centre minus black-square middle (+ = further along)
#define END_CENTRE_MAX_CM    12.0f   // largest forward/back correction (larger = something is wrong)
#define END_SIDE_OK_CM       1.0f    // |L - R| / 2 up to this = centred sideways, no left-wall turns
                                     // (-1 = always centre on the left wall)
#define LINE_END_MARKER_MAX_CM 45.0f // no end special cell within this distance = stop anyway
                                     // (black part ~12 + white 3.5 + black 12 + white 3.5 cm)
#define LINE_MIN_FOLLOW_CM   30.0f   // no 'line ended' check until this far along the line (ramp at the start lifts the IR array)
#define LINE_LOST_MS         1500    // line lost (all white) this long = stop line mode (the corner
                                     // pivot runs meanwhile: long enough for a 90 deg turn)

// --- QUICK special cells: ONLY the quick fast runs (mission_run DIP setting 9 = SW1+SW4) ---
// Nothing above uses these: every other DIP setting keeps the values above. Starting values,
// NOT tuned on the robot yet.
// The line starts a fixed distance from the 4x4 exit cell centre. The first quick run measures
// it and saves it in EEPROM (with the line length); later quick runs drive the first
// (distance - LINE_APPROACH_MARGIN_CM) at QUICK_LINE_APPROACH_DUTY, then search at
// QUICK_LINE_SEARCH_DUTY. The line check runs the whole time, so a line seen early still ends it.
#define LINE_APPROACH_MARGIN_CM  5.0f    // slow search starts this far before the saved line distance
#define LINE_APPROACH_RAMP_MS    200     // duty rises from the search duty to the approach duty in this time
#define LINE_APPROACH_DECEL_CM   4.0f    // ...and falls back to the search duty over this distance
#define QUICK_LINE_SEARCH_DUTY   30      // slow search for the line (after the fast approach)
#define QUICK_LINE_APPROACH_DUTY 50.0f   // fast part of the search (saved line distance, from the 4x4)
#define QUICK_LINE_END_DUTY      40.0f   // straight drive over the end special cell
#define QUICK_END_SLOW_CM        4.0f    // last cm before the roll target at QUICK_END_SLOW_DUTY
#define QUICK_END_SLOW_DUTY      25.0f   // (less coasting, so less forward correction afterwards)
// Line following, only once a line length is saved (the quick run saves it after its first run;
// until then the std LINE_BASE_DUTY is used all the way): faster, and slower for the last cm.
#define QUICK_LINE_BASE_DUTY     65.0f   // duty % with the line centred (std LINE_BASE_DUTY 60)
#define QUICK_LINE_CORNER_DUTY   30.0f
#define QUICK_LINE_SLOW_ERROR    3000
#define QUICK_LINE_BRAKE_CM      15.0f   // the last cm of the saved line length at QUICK_LINE_BRAKE_DUTY,
#define QUICK_LINE_BRAKE_DUTY    45.0f   // so the end of the line is reached slowly
// End special cell: the gyro runs during the end cell drive (zeroed when it starts, bias from the
// start of the fast run), so after the stop there is no gyro recalibration and no long wait.
// Falls back to the recalibrating centring (QUICK_SETTLE_MS, QUICK_GYRO_CAL_SAMPLES) with
// QUICK_SIDE_TURNS 1 or when the gyro is not ready.
#define QUICK_FLY_SETTLE_MS      80      // coast to a stop before reading the stop position
#define QUICK_LOG_SIDE           1       // 1 = one side-wall reading (~0.1 s) logged on the way, for tuning;
                                         // 0 = none (no side reading at all when side turns are off)
#define QUICK_SETTLE_MS          150     // fallback centring: wait before the gyro recalibration (std 300)
#define QUICK_GYRO_CAL_SAMPLES   60      // fallback centring: std 100 (2 ms each; refuses if moved)
#define QUICK_SKEW_OFFSET_MAX_DEG 4.0f   // skew up to this: no turn, North set as a heading offset
                                         // (bigger, up to SKEW_MAX_DEG: turn as in the std centring)
#define QUICK_FWD_MIN_CM         1.0f    // forward/back correction only from this error (std 0.5)
#define QUICK_SIDE_OK_CM         1.5f    // |L - R| / 2 up to this = centred sideways (std 1.0)
#define QUICK_SIDE_TURNS         0       // 0 = never the 90-degree side centring, left to the 9x9
                                         // wall steering; 1 = as the std centring (with QUICK_SIDE_OK_CM)
#define QUICK_FINAL_WAIT_MS      50      // gyro wait at the end of the centring (std 100)


// ======================================================================================
// 10. DIRECTIONS (currentHeading in MotorDriver)
// ======================================================================================
#define NORTH 0
#define EAST 1
#define SOUTH 2
#define WEST 3

#endif // CONFIG_H
