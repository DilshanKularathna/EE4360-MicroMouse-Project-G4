// Maze robot sketch: mapping + goal runs, straight-line tuning stages and dead-end tests.
// All robot code is in the libraries; this file only picks what runs (build flags in
// platformio.ini) and sets the module options from them.
//
//   lib/Motion   Sensing (ultrasonic helpers, hand signal), StraightMove (one straight move,
//                speed rows), HeadingFix (heading correction from the walls), Turns (turns,
//                squaring up on walls)
//   lib/MazeRun  MazeNav (position, facing, centring, driving a route), Explore (mapping run,
//                white cell), GoalRun (goal run, DIP/EEPROM entry mazeMain)
//   lib/Tuning   tuning stages 1-4, wall autotune, dead-end and centring tests
//   include/config.h  every tuning value
//
// To write another test: include the same headers, set driveOpt / mazeOpt in setup() and call
// the functions you need (e.g. moveForwardCells(), turnBy(), exploreMaze(), stageRun()).

#include <Arduino.h>
#include "config.h"
#include "globals.h"
#include "Ultrasonic.h"
#include "MotorDriver.h"
#include "StatusLed.h"
#include "Gyro.h"
#include "LineFollower.h"
#include "Maze.h"
#include "Sensing.h"
#include "StraightMove.h"
#include "Turns.h"
#include "MazeNav.h"
#include "Explore.h"
#include "GoalRun.h"
#include "Tuning.h"
#include "OtgLogStore.h"

float frontDist, leftDist, rightDist;   // used by the Ultrasonic library

// ================================================================
// WHAT RUNS (set from platformio.ini, defaults here)
// ================================================================
// ---- Straight-line tuning stages (guide: Doc/straight_tuning.md) ----
// 0 = normal maze run
// 1 = distance only: no steering at all, measure the distance with a tape
// 2 = encoders only: keep the left and right tick counts equal (ENC_SYNC_KP)
// 3 = gyro only: hold the start heading (headingKp, headingKd), side walls ignored
// 4 = gyro + side walls: the same steering as the maze run, in a straight corridor
// In stages 1-4 every run starts with the hand signal and drives TUNE_CELLS cells.
#ifndef TUNE_STAGE
#define TUNE_STAGE 0
#endif
#ifndef TUNE_CELLS
#define TUNE_CELLS 1
#endif
// Tuning row for stages 1-4: 0 = SPEED_EXPLORE (one move per cell, as tuned),
// 1 = SPEED_FAST3 (all TUNE_CELLS in one move, as in the goal run).
#ifndef TUNE_SPEED
#define TUNE_SPEED 0
#endif
#define AUTOTUNE_WALLS 0   // 1 = run the wall-centring autotune in a straight corridor instead of solving
#define TUNE_START_SET 0   // first set to run (0-11): use it to continue after a crash
#define TUNE_MOVES 4       // cells to drive each way (the end wall stops it early if the corridor is shorter)

// 1 = bump test (touches), 2 = no-touch centring test. Robot in a dead end, facing out.
#ifndef DEADEND_TEST
#define DEADEND_TEST 0
#endif

// 1 = map the real maze with the Maze library (env:maze_explore).
// The robot starts in the bottom-left cell facing North: the maze lies ahead and to the right.
#ifndef MAZE_EXPLORE
#define MAZE_EXPLORE 1
#endif
#ifndef MAZE_SIZE
#define MAZE_SIZE 4                          // cells per side (max 9)
#endif
#ifndef MAZE_GOAL
#define MAZE_GOAL (MAZE_SIZE * MAZE_SIZE - 1)   // cell index, default top-right
#endif
// 1 = mapping looks for the white special cell with the IR array; the cell found becomes the
// goal (G). 0 = MAZE_GOAL is the goal. Off in the tuning stages (keeps their loop timing).
#ifndef WHITE_CELL
#define WHITE_CELL (MAZE_EXPLORE && TUNE_STAGE == 0)
#endif
// 1 = keep exploring after the white cell is found, but only the cells that could still hold a
// faster route to it (time model: ROUTE_* in config.h), until the goal run is proven fastest;
// then drive back to it and stop.
// 0 = stop the moment the white cell is found (the goal run uses the fastest KNOWN route).
#ifndef MAP_PROVE_SHORTEST
#define MAP_PROVE_SHORTEST 1
#endif
// Straight-move tuning row (config.h) used in the goal run. Mapping always uses SPEED_EXPLORE.
#ifndef GOAL_RUN_SPEED
#define GOAL_RUN_SPEED SPEED_FAST3
#endif

// 1 = at dead ends (and at the start): turn, back gently into the wall to square up,
// reset the gyro, drive to the cell centre. TOUCHES THE WALL. Measure BUMP_TO_CENTER_CM first.
#ifndef DEADEND_SQUARE
#define DEADEND_SQUARE 0
#endif
// 1 = no-touch centring: at dead ends (and at the start) the front sensor is used on two
// walls in turn - the wall ahead fixes the forward position, a side wall the sideways one.
// The heading is not reset (that needs contact or a second front sensor).
#ifndef DEADEND_CENTER
#define DEADEND_CENTER 0
#endif

// 1 = watch the IR array during moves for the special cell (white strip / black square /
// white strip). A found pattern stops the move and sets lineModePending (line mode itself is
// in lib/LineFollower, test it with env:line_mode_test).
#ifndef LINE_MODE
#define LINE_MODE 0
#endif

#ifndef LOG_MOVE
#define LOG_MOVE 0         // 0 = off, 1 = text lines for the log file, 2 = Teleplot graph lines
#endif

// Normal maze runs: after each move, fix the gyro heading from the angle of the side walls.
// Off in the tuning stages and the autotune so their measurements stay comparable.
// Can be switched off with -DHEADING_FROM_WALLS=0.
#ifndef HEADING_FROM_WALLS
#define HEADING_FROM_WALLS (TUNE_STAGE == 0 && !AUTOTUNE_WALLS)
#endif
// Heading correction from the held centring angle (HOLD_* in config.h). Switch off with
// -DHEADING_HOLD_FIX=0.
#ifndef HEADING_HOLD_FIX
#define HEADING_HOLD_FIX HEADING_FROM_WALLS
#endif

// Build flags -> module options
static void setOptions() {
    driveOpt.steerWalls       = (TUNE_STAGE == 0 || TUNE_STAGE == 4);
    driveOpt.steerGyro        = (TUNE_STAGE == 0 || TUNE_STAGE == 3 || TUNE_STAGE == 4);
    driveOpt.steerEnc         = (TUNE_STAGE == 2);
    driveOpt.headingFromWalls = HEADING_FROM_WALLS;
    driveOpt.holdFix          = HEADING_HOLD_FIX;
    driveOpt.whiteCheck       = WHITE_CELL;
    driveOpt.lineMarker       = LINE_MODE;
    driveOpt.plotHeading      = (TUNE_STAGE == 3);
    driveOpt.logMove          = LOG_MOVE;

    mazeOpt.size          = MAZE_SIZE;
    mazeOpt.fixedGoal     = MAZE_GOAL;
    mazeOpt.proveShortest = MAP_PROVE_SHORTEST;
    mazeOpt.deadEndCentre = DEADEND_CENTER;
    mazeOpt.deadEndSquare = DEADEND_SQUARE;
    mazeOpt.goalSpeed     = &GOAL_RUN_SPEED;
}

void setup() {
    ledBegin();       // status LED pin driven LOW from the start (not floating)
    Serial.begin(115200);
    delay(1000);
    otgLogDump();   // last on-the-go goal run saved in EEPROM (tools/dump_log.ps1 catches it)

    setOptions();
    initEncoders();
    if (LINE_MODE || WHITE_CELL) lineBegin();

    if (!gyroBegin()) {
        Serial.println("MPU-6050 NOT FOUND: no heading hold, encoder turns");
    } else {
        Serial.println("Calibrating gyro, keep the robot still...");
        if (!gyroCalibrate()) Serial.println("Warning: robot moved during gyro calibration");
    }

    pinMode(PIN_LEFT_RPWM, OUTPUT);
    pinMode(PIN_LEFT_LPWM, OUTPUT);
    pinMode(PIN_RIGHT_RPWM, OUTPUT);
    pinMode(PIN_RIGHT_LPWM, OUTPUT);

    pinMode(PIN_ULTRA_FRONT_TRIG, OUTPUT);
    pinMode(PIN_ULTRA_FRONT_ECHO, INPUT);
    pinMode(PIN_ULTRA_LEFT_TRIG, OUTPUT);
    pinMode(PIN_ULTRA_LEFT_ECHO, INPUT);
    pinMode(PIN_ULTRA_RIGHT_TRIG, OUTPUT);
    pinMode(PIN_ULTRA_RIGHT_ECHO, INPUT);

    Serial.println("========================================");
    Serial.println("MAZE ROBOT - READY");
    Serial.println("========================================");

    if (TUNE_STAGE != 0) {
        printStageHeader(TUNE_STAGE, TUNE_CELLS, TUNE_SPEED);
        return;
    }

    if (AUTOTUNE_WALLS) runWallAutotune(TUNE_START_SET, TUNE_MOVES);
}

void loop() {
    if (DEADEND_TEST == 1) { deadEndTest(); return; }   // bump test, one per hand signal
    if (DEADEND_TEST == 2) { centreTest();  return; }   // no-touch test, one per hand signal
    if (TUNE_STAGE != 0) { stageRun(TUNE_STAGE, TUNE_CELLS, TUNE_SPEED); return; }
    if (MAZE_EXPLORE) {   // one mapping run; press reset for another
        static bool done = false;
        if (!done) { done = true; mazeMain(); }
        return;
    }
}
