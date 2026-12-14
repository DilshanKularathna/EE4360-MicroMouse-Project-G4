#include "Mission.h"
#include "config.h"
#include "MotorDriver.h"
#include "MazeStore.h"
#include "StraightMove.h"
#include "MazeNav.h"
#include "Explore.h"
#include "Gyro.h"
#include "Turns.h"
#include "Sensing.h"
#include "GoalRun.h"
#include "OtgGoal.h"
#include "ModeSelect.h"
#include "EventLog.h"
#include "MazePrint.h"
#include <EEPROM.h>
#include "OtgRoute.h"
#include "MissionInternal.h"
#include "MissionFlow.h"
// Run speeds (MAP_SPEED, STOP_RUN_SPEED, the on-the-go / flow profiles): config.h section 0

#include "StatusLed.h"
#include "Ultrasonic.h"                // leftDist / rightDist (side reading logged by the quick centring)

// Mapping (4x4 and 9x9): drive through already visited cells as one route at the mapping speed,
// no stop and sensing in each cell (straights in one move; the robot stops only to turn).
#ifndef MISSION_FAST_BACKTRACK
#define MISSION_FAST_BACKTRACK 1
#endif

// Sets the mapping-through-visited-cells options (both mazes)
static void missionBacktrackOptions() {
    mazeOpt.fastBacktrack = MISSION_FAST_BACKTRACK;
}

bool missionSmallMaze(uint8_t size, bool patternStop) {
    Serial.println(F("=== STAGE 1: small maze, until the special cell ==="));
    driveOpt.whiteCheck  = false;          // no white goal cell in the small maze
    driveOpt.lineMarker  = true;           // watch for the special cell during every move
    // patternStop false: the special cell is only the maze exit (method A, map); the IR array
    // just counts white floor per cell (method B, log). 2026-12-07 18:07: the pattern fired on
    // the 4x4 floor in a wrong cell (5,4) and the run ended at the line stage.
    driveOpt.markerStop  = patternStop;
    // The start corner and facing are not fixed (2026-12-07: started facing a wall, and with the
    // maze to the left): map on a grid of 2*size+1 (9 for the 4x4) with the robot in the middle, so
    // the 4x4 fits around it whichever way it lies AND the exit's outside neighbour is still on the
    // grid (2026-12-13: on a 7x7 grid a corner start put the exit on the grid edge, where the open
    // side was stored as a wall and the exit was never found). The cells outside the real maze stay
    // behind its walls.
    mazeOpt.size          = min(2 * size + 1, (int)MAZE_MAX_SIZE);
    mazeOpt.realSize      = size;
    mazeOpt.startMiddle   = true;
    mazeOpt.stopAtMarker  = true;
    mazeOpt.proveShortest = false;
    mazeOpt.storeSlot     = MAZE_SLOT_SMALL;
    missionBacktrackOptions();             // visited cells in one go (the exit is found from the map)

    elog.println(F("STAGE 1: small maze"));
    useSpeed(MAP_SPEED);
    bool ok = exploreMaze();
    useSpeed(SPEED_EXPLORE);
    driveOpt.markerStop = true;
    stopMotors();
    if (!ok) Serial.println(F("STAGE 1 FAILED: special cell not reached (or map not saved)"));
    elog.println(ok ? F("STAGE 1 ok") : F("STAGE 1 FAILED"));
    return ok;
}

// ======================================================================================
// QUICK special cells: the quick fast runs only (mission_run DIP setting 9, see
// fastRunsQuick). Separate functions and settings (config.h QUICK_*): none of the std stages
// (missionLine, missionCentreEndCell, fastRuns, ...) uses any of this.
// ======================================================================================

// Line length (distance followed until the end of the line was seen), saved by the quick run:
// uint16 in 0.1 cm at 3998. 0xFFFF (erased) and out of range = not saved.
static const int LINE_LEN_ADDR = 3998;    // after the line distance (3992..3997), before IR_CAL_ADDR (4000)
static_assert(LINE_LEN_ADDR + 2 <= IR_CAL_ADDR, "line length overlaps the IR calibration");
#define LINE_LEN_MIN_CM 20.0f
#define LINE_LEN_MAX_CM 3000.0f

static bool loadLineLen(float &cm) {
    uint16_t v;
    elogHold();
    EEPROM.get(LINE_LEN_ADDR, v);
    elogRelease();
    cm = v / 10.0f;
    return cm >= LINE_LEN_MIN_CM && cm <= LINE_LEN_MAX_CM;
}

static void saveLineLen(float cm) {
    if (cm < LINE_LEN_MIN_CM || cm > LINE_LEN_MAX_CM) return;
    uint16_t v = (uint16_t)(cm * 10.0f + 0.5f);
    elogHold();
    EEPROM.put(LINE_LEN_ADDR, v);          // writes only the bytes that changed
    elogRelease();
    Serial.print(F("Line length saved: ")); Serial.print(cm, 1); Serial.println(F(" cm"));
    elog.print(F("line length saved ")); elog.println(cm, 1);
}

// The gyro runs while the robot drives over the end special cell: zeroed when that drive starts
// (the bias is the one from the start of the fast run), updated every step. After the stop the
// centring then needs no gyro recalibration and no long wait. quickGyroLive: that happened.
static bool quickGyroLive = false;
static void quickEndStart() { if (gyroReady()) { gyroResetYaw(); quickGyroLive = true; } }
static void quickEndTick()  { if (quickGyroLive) gyroUpdate(); }

// The tuning of a quick line run. With a saved line length the line is followed faster and slowly
// over its last QUICK_LINE_BRAKE_CM; without one the std speed all the way (nothing to brake by).
// Read from the EEPROM before the hand signal (quickPrefetch): elogHold() may wait for the run log
// to drain, which must not happen at the start of the line stage.
static float quickLenCm = 0.0f;           // 0 = no line length saved
static void quickPrefetch() { float len; quickLenCm = loadLineLen(len) ? len : 0.0f; }

static LineTuning quickTuning;
static const LineTuning *quickTuningInit() {
    float len   = quickLenCm;
    bool  known = len > 0.0f;
    quickTuning = {QUICK_LINE_SEARCH_DUTY, QUICK_LINE_APPROACH_DUTY, QUICK_LINE_END_DUTY,
                   QUICK_END_SLOW_CM, QUICK_END_SLOW_DUTY,
                   known ? QUICK_LINE_BASE_DUTY : LINE_BASE_DUTY, QUICK_LINE_CORNER_DUTY, QUICK_LINE_SLOW_ERROR,
                   known ? len : 0.0f, QUICK_LINE_BRAKE_CM, QUICK_LINE_BRAKE_DUTY,
                   quickEndStart, quickEndTick, false};
    if (known) { Serial.print(F("Saved line length ")); Serial.print(len, 1);
                 Serial.print(F(" cm -> base duty ")); Serial.print(QUICK_LINE_BASE_DUTY, 0);
                 Serial.print(F(", ")); Serial.print(QUICK_LINE_BRAKE_DUTY, 0);
                 Serial.print(F(" over the last ")); Serial.print(QUICK_LINE_BRAKE_CM, 0); Serial.println(F(" cm")); }
    else       Serial.println(F("No line length saved: std line speed, this run saves it"));
    return &quickTuning;
}

// Stage 2 of a quick fast run (robot on the start special cell facing the line): quick line mode,
// then the quick centring. Prints the per-phase times on Serial and in the run log.
LineModeResult missionLineQuick(float fastCm) {
    Serial.println(F("=== STAGE 2: line following (QUICK) ==="));
    elog.println(F("STAGE 2: line QUICK"));
    driveOpt.lineMarker = false;           // turns must not reset the marker bands (centring)
    quickGyroLive = false;
    LineModeResult r = runLineModeQuick(fastCm, *quickTuningInit());
    stopMotors();
    lineModePending     = false;
    Serial.print(F("STAGE 2 result: ")); Serial.println(lineModeResultName(r));
    elog.print(F("STAGE 2 result: ")); elog.print(lineModeResultName(r));
    elog.print(F(", stack free ")); elog.println(elogStackFree());
    if (r == LINE_DONE_END) missionCentreEndCellQuick();
    phasePrint(Serial);
    phasePrint(elog);
    return r;
}

LineModeResult missionLine(bool finishMarker, bool sideTurns) {
    Serial.println(F("=== STAGE 2: line following ==="));
    elog.println(F("STAGE 2: line"));
    driveOpt.lineMarker = false;           // turns must not reset the marker bands (centring)
    LineModeResult r = runLineMode(finishMarker);
    stopMotors();
    lineModePending     = false;
    Serial.print(F("STAGE 2 result: ")); Serial.println(lineModeResultName(r));
    elog.print(F("STAGE 2 result: ")); elog.print(lineModeResultName(r));
    elog.print(F(", stack free ")); elog.println(elogStackFree());
    if (r == LINE_DONE_END) missionCentreEndCell(sideTurns);
    // Line trace (only built with -DLINE_TRACE=1, env:mission_line): written after the robot has
    // stopped and centred, so it never slows the run. The EEPROM takes ~10 s for it.
    if (lineTraceSave(Serial)) {
        stopMotors();
        Serial.println(F("Saving the line trace to the EEPROM (~10 s) - do NOT switch off or reset..."));
        pinMode(LED_BUILTIN, OUTPUT);
        digitalWrite(LED_BUILTIN, HIGH);   // board LED on while saving
        lineTraceSave(elog);
        elogHold();                        // wait until every byte is in the EEPROM
        elogRelease();
        digitalWrite(LED_BUILTIN, LOW);    // off = saved
        Serial.println(F("LINE TRACE SAVED - safe to switch off. Read it with tools\\dump_log.ps1"));
    }
    return r;
}

void missionCentreEndCell(bool sideTurns) {
    Serial.println(F("=== Centring on the end special cell ==="));
    delay(300);                            // let the robot coast to a stop

    float stopCm = lineOdoCm();             // where the array stopped (marker distance scale)

    // The gyro was not updated while following the line: start it fresh here (robot still).
    // yaw 0 = the heading the robot crossed the cell with. North = yaw -skew. The yaw is NOT reset
    // after any turn below, so turn errors stay measured and the next turns correct them.
    if (gyroReady()) { gyroCalibrate(100); gyroResetYaw(); }
    headingRef = 0.0f;

    // 1) Square up: turn by the skew measured on the marker edges
    float   skew;
    uint8_t edges;
    if (!skewMeasure(skew, edges)) {
        Serial.println(F("  skew: not measured - not corrected"));
        elog.println(F("centre: skew not measured"));
    } else {
        Serial.print(F("  skew ")); Serial.print(skew, 1);
        Serial.print(F(" deg (from ")); Serial.print(edges); Serial.println(F(" edges, + = pointing right)"));
        elog.print(F("centre: skew ")); elog.print(skew, 1); elog.println(F(" deg"));
        if (fabs(skew) > SKEW_MAX_DEG) {
            Serial.println(F("  skew too large to trust - not corrected"));
        } else if (fabs(skew) >= SKEW_MIN_DEG) {
            turnBy(-skew);                 // headingRef = -skew = North
            stopMotors();
            if (gyroReady()) gyroWait(100);
            Serial.print(F("  squared up: target ")); Serial.print(headingRef, 1);
            Serial.print(F(" deg, yaw now "));      Serial.println(gyroYaw(), 1);
        }
    }

    // 2) Forward / back: axle onto the middle of the black square
    float blackCm, white2Cm;
    if (markerBands(blackCm, white2Cm)) {
        float centreCm = (blackCm + white2Cm) / 2.0f + MARKER_CENTRE_OFFSET_CM;   // where the array saw it
        float axleCm   = stopCm - IR_ARRAY_AHEAD_CM;                            // same distance scale
        float move     = centreCm - axleCm;
        Serial.print(F("  black square ")); Serial.print(blackCm, 1);
        Serial.print(F("-"));               Serial.print(white2Cm, 1);
        Serial.print(F(" cm, array stopped at ")); Serial.print(stopCm, 1);
        Serial.print(F(" cm -> move "));    Serial.print(move, 1); Serial.println(F(" cm"));
        if (fabs(move) > END_CENTRE_MAX_CM) {
            Serial.println(F("  correction too large - forward centring skipped (check IR_ARRAY_AHEAD_CM)"));
        } else if (fabs(move) >= 0.5f) {
            driveStraightCm(move);
        }
    } else {
        Serial.println(F("  marker bands not known - forward centring skipped"));
    }

    // 3) Sideways: both side walls nearly equal = already centred, no turns. Otherwise turn to
    //    the left wall, set the distance with the front sensor, turn back (the on-the-go fast run
    //    has little room to correct a sideways error on its first leg).
    float f, l, r;
    senseMedian(f, l, r);
    bool  bothWalls = l >= 0 && l < WALL_THRESHOLD && r >= 0 && r < WALL_THRESHOLD;
    float side      = (l - r) / 2.0f;      // + = robot right of the centre
    Serial.print(F("  side walls L=")); Serial.print(l, 1); Serial.print(F(" R=")); Serial.println(r, 1);
    elog.print(F("centre: L ")); elog.print(l, 1); elog.print(F(" R ")); elog.print(r, 1);
    if (bothWalls && fabs(side) <= END_SIDE_OK_CM) {
        Serial.println(F("  centred sideways - no turns"));
        elog.println(F(" ok"));
    } else if (!sideTurns) {
        // Fast-run setting without the turn centring: the 9x9 run's wall steering takes the
        // sideways error out on the first leg (saves two 90 turns and the front-wall centring)
        Serial.println(F("  off centre sideways - turn centring OFF for this run, left to the 9x9 wall steering"));
        elog.println(F(" no turns (off)"));
    } else {
        elog.println(F(" -> left wall"));
        turnBy(-90.0f);
        Serial.print(F("  facing left wall: yaw ")); Serial.print(gyroYaw(), 1);
        Serial.print(F(" (target "));                Serial.print(headingRef, 1); Serial.println(')');
        centreOnFrontWall(F("left"));
        turnBy(90.0f);
    }
    stopMotors();
    if (gyroReady()) gyroWait(100);
    // Make North = yaw 0 by moving the zero, not resetting: what is left of the turn error stays
    // in the yaw, and the 9x9's first moves hold the true North.
    float off = gyroYaw() - headingRef;    // + = robot still pointing right of North
    gyroShiftYaw(-headingRef);
    headingRef = 0.0f;
    Serial.print(F("Centred on the end special cell, facing 9x9 North (heading error "));
    Serial.print(off, 1); Serial.println(F(" deg)."));
    elog.print(F("centre: done, heading error ")); elog.print(off, 1); elog.println(F(" deg"));
}

// ---- QUICK centring (env:mission_run_quick only): a separate function, the std one is untouched ----
// Same end state as missionCentreEndCell() (axle on the cell centre, facing 9x9 North, yaw measured
// from North), less time:
//  - the gyro kept running over the end special cell (quickEndStart/Tick): no recalibration, only
//    QUICK_FLY_SETTLE_MS to come to a stop. Without a live gyro, or with QUICK_SIDE_TURNS 1, the
//    recalibrating sequence is used (QUICK_SETTLE_MS, QUICK_GYRO_CAL_SAMPLES).
//  - a skew up to QUICK_SKEW_OFFSET_MAX_DEG is not turned out: North is set as a heading offset
//    and the first 9x9 move's heading control takes it out (the 9x9 routes measure the yaw against
//    headingRef and do not reset it). Larger skews, up to SKEW_MAX_DEG, are turned out as before.
//  - forward correction only from QUICK_FWD_MIN_CM, no side reading unless it is logged/used.
void missionCentreEndCellQuick() {
    Serial.println(F("=== Centring on the end special cell (QUICK) ==="));
    elog.println(F("centre: QUICK"));

    const bool wantSide = QUICK_SIDE_TURNS;
    const bool live     = quickGyroLive && gyroReady() && !wantSide;
    quickGyroLive = false;
    float yaw0 = 0.0f;                     // the yaw the robot stopped with
    if (live) {
        gyroWait(QUICK_FLY_SETTLE_MS);     // coasts to a stop, the gyro keeps integrating
        yaw0 = gyroYaw();
    } else {
        delay(QUICK_SETTLE_MS);
        if (gyroReady()) { gyroCalibrate(QUICK_GYRO_CAL_SAMPLES); gyroResetYaw(); }
    }
    float stopCm = lineOdoCm();            // where the array stopped (marker distance scale)
    headingRef   = yaw0;
    bool turned  = false;
    phaseMark(F("settle"));

    // 1) Skew from the marker edges: small = heading offset, larger = turn
    float   skew;
    uint8_t edges;
    if (!skewMeasure(skew, edges)) {
        Serial.println(F("  skew: not measured - not corrected"));
        elog.println(F("centre: skew not measured"));
    } else {
        Serial.print(F("  skew ")); Serial.print(skew, 1);
        Serial.print(F(" deg (from ")); Serial.print(edges); Serial.println(F(" edges, + = pointing right)"));
        elog.print(F("centre: skew ")); elog.print(skew, 1); elog.println(F(" deg"));
        if (fabs(skew) > SKEW_MAX_DEG) {
            Serial.println(F("  skew too large to trust - not corrected"));
        } else if (fabs(skew) >= SKEW_MIN_DEG) {
            if (fabs(skew) <= QUICK_SKEW_OFFSET_MAX_DEG) {
                headingRef = yaw0 - skew;  // North, without turning
                Serial.print(F("  skew kept as a heading offset: North = ")); Serial.print(headingRef - yaw0, 1);
                Serial.println(F(" deg from here (no turn)"));
                elog.println(F("centre: skew as offset"));
            } else {
                turnBy(-skew);             // headingRef = yaw0 - skew = North
                stopMotors();
                turned = true;
                if (gyroReady()) gyroWait(100);
                Serial.print(F("  squared up: target ")); Serial.print(headingRef, 1);
                Serial.print(F(" deg, yaw now "));      Serial.println(gyroYaw(), 1);
            }
        }
    }
    phaseMark(F("skew"));

    // 2) Forward / back: axle onto the middle of the black square
    float blackCm, white2Cm;
    if (markerBands(blackCm, white2Cm)) {
        float centreCm = (blackCm + white2Cm) / 2.0f + MARKER_CENTRE_OFFSET_CM;
        float axleCm   = stopCm - IR_ARRAY_AHEAD_CM;
        float move     = centreCm - axleCm;
        Serial.print(F("  black square ")); Serial.print(blackCm, 1);
        Serial.print(F("-"));               Serial.print(white2Cm, 1);
        Serial.print(F(" cm, array stopped at ")); Serial.print(stopCm, 1);
        Serial.print(F(" cm -> move "));    Serial.print(move, 1); Serial.println(F(" cm"));
        if (fabs(move) > END_CENTRE_MAX_CM) {
            Serial.println(F("  correction too large - forward centring skipped (check IR_ARRAY_AHEAD_CM)"));
        } else if (fabs(move) >= QUICK_FWD_MIN_CM) {
            driveStraightCm(move);         // holds headingRef, so it also starts taking the offset out
        }
    } else {
        Serial.println(F("  marker bands not known - forward centring skipped"));
    }
    phaseMark(F("fwd"));

    // 3) Sideways: the 90-degree centring only with QUICK_SIDE_TURNS; otherwise at most one reading
    //    for the log (QUICK_LOG_SIDE), the first 9x9 leg's wall steering takes the error out
    if (wantSide) {
        float f, l, r;
        senseMedian(f, l, r);
        bool  bothWalls = l >= 0 && l < WALL_THRESHOLD && r >= 0 && r < WALL_THRESHOLD;
        float side      = (l - r) / 2.0f;
        Serial.print(F("  side walls L=")); Serial.print(l, 1); Serial.print(F(" R=")); Serial.println(r, 1);
        elog.print(F("centre: L ")); elog.print(l, 1); elog.print(F(" R ")); elog.print(r, 1);
        if (bothWalls && fabs(side) <= QUICK_SIDE_OK_CM) {
            Serial.println(F("  centred sideways - no turns"));
            elog.println(F(" ok"));
        } else {
            elog.println(F(" -> left wall"));
            turnBy(-90.0f);
            centreOnFrontWall(F("left"));
            turnBy(90.0f);
            turned = true;
        }
    } else if (QUICK_LOG_SIDE) {
        readAllSensorsGyro();              // one reading, the gyro keeps running
        Serial.print(F("  side walls L=")); Serial.print(leftDist, 1); Serial.print(F(" R=")); Serial.print(rightDist, 1);
        Serial.println(F(" (logged only, no sideways centring)"));
        elog.print(F("centre: L ")); elog.print(leftDist, 1); elog.print(F(" R ")); elog.print(rightDist, 1);
        elog.println(F(" no turns (quick)"));
    }
    phaseMark(F("side"));

    // North = yaw 0 by moving the zero, not resetting: what is left of the offset or the turn error
    // stays in the yaw, and the 9x9's first moves hold the true North.
    stopMotors();
    if (turned && gyroReady()) gyroWait(QUICK_FINAL_WAIT_MS);
    else if (gyroReady())      gyroUpdate();
    float off = gyroYaw() - headingRef;    // + = robot still pointing right of North
    gyroShiftYaw(-headingRef);
    headingRef = 0.0f;
    Serial.print(F("Centred on the end special cell, facing 9x9 North (heading error "));
    Serial.print(off, 1); Serial.println(F(" deg)."));
    elog.print(F("centre: done, heading error ")); elog.print(off, 1); elog.println(F(" deg"));
    phaseMark(F("done"));
}

bool missionSmallAndLine(uint8_t size, bool patternStop) {
    unsigned long start = millis();
    if (!missionSmallMaze(size, patternStop)) return false;
    // exploreMaze() ends on the marker (pattern seen) or on the maze exit cell (method A, cell
    // centre facing the exit): no new hand signal, go straight into line mode
    if (mazeExitStart) Serial.println(F("Special cell from the map (maze exit): searching for the line ahead"));
    LineModeResult r = missionLine(!mazeExitStart);
    Serial.print(F("Stages 1+2 time: ")); Serial.print((millis() - start) / 1000.0f, 1);
    Serial.println(F(" s (from the hand signal)"));
    return r == LINE_DONE_END;
}

// Faster 9x9 mapping (build flags, both off by default):
//   MISSION_PROVE_ROUTE=1   stop mapping once no unvisited cell can give a faster route to the
//                           white cell (instead of mapping every cell)
//   MISSION_FAST_BACKTRACK=1 drive through visited cells as one route, no sensing in each
//                           (both mazes, see the top of this file)
#ifndef MISSION_PROVE_ROUTE
#define MISSION_PROVE_ROUTE 1
#endif

bool missionMainMaze(bool fromLine, bool exploreAll) {
    Serial.println(F("=== STAGE 3: 9x9 maze, until the white cell ==="));
    driveOpt.whiteCheck   = true;          // goal = white cell
    driveOpt.lineMarker   = false;
    mazeOpt.size          = 9;
    mazeOpt.fixedGoal     = MAZE_NO_CELL;
    mazeOpt.stopAtMarker  = false;
    mazeOpt.proveShortest = false;         // as env:maze_explore (MAP_PROVE_SHORTEST=0)
    mazeOpt.goalSpeed     = &STOP_RUN_SPEED;
    mazeOpt.storeSlot     = MAZE_SLOT_MAIN;
    mazeOpt.fromLine      = fromLine;
    mazeOpt.startMiddle   = false;         // 9x9: start = bottom-left (the end special cell)
    mazeOpt.realSize      = 0;
    mazeOpt.startNotGoal  = true;          // start = end special cell, white strip under the array
    mazeOpt.exploreAll    = exploreAll;
    mazeOpt.driveToGoal   = false;         // mapping ends where the last cell was mapped, map saved
#if MISSION_PROVE_ROUTE
    mazeOpt.exploreAll    = false;         // map only until the fastest route is proven
    mazeOpt.proveShortest = true;
    mazeOpt.proveByRoute  = true;          // usefulUnvisited needs ~2.6 KB of stack: too much here
#endif
    missionBacktrackOptions();

    elog.println(exploreAll ? F("STAGE 3: 9x9 maze, full mapping") : F("STAGE 3: 9x9 maze"));
    useSpeed(MAP_SPEED);
    bool ok = exploreMaze();
    useSpeed(SPEED_EXPLORE);
    mazeOpt.fromLine = false;              // speed runs start from the hand signal
    stopMotors();
    if (!ok) Serial.println(F("STAGE 3 FAILED: white cell not reached (or map not saved)"));
    elog.println(ok ? F("STAGE 3 ok, map saved") : F("STAGE 3 FAILED"));
    return ok;
}

// 9x9 options for speed runs (map from EEPROM slot MAZE_SLOT_MAIN)
static void mainMazeOptions() {
    driveOpt.whiteCheck   = true;
    driveOpt.lineMarker   = false;
    mazeOpt.size          = 9;
    mazeOpt.goalSpeed     = &STOP_RUN_SPEED;
    mazeOpt.storeSlot     = MAZE_SLOT_MAIN;
    mazeOpt.fromLine      = false;
    mazeOpt.startMiddle   = false;
    mazeOpt.startNotGoal  = true;
    mazeStart             = 0;
}

static void speedRuns(bool otg) {
    mainMazeOptions();
    // After a reset (DIP SW2) the map is only in EEPROM
    if (!mazeLoad(mazeMap, MAZE_SLOT_MAIN) || mazeMap.goal() == MAZE_NO_CELL || mazeMap.size() != 9) {
        Serial.println(F("No saved 9x9 map with a goal: map the 9x9 first (DIP all off, SW1 or SW3)."));
        elog.println(F("SPEED RUN: no saved 9x9 map"));
        return;
    }
    while (true) {
        if (otg) otgGoalRun(); else goalRun();
    }
}

void missionMain() {
    modeBegin();
    uint8_t mode = modeReadStable();
    Serial.print(F("DIP: ")); modePrint(mode);
#ifdef MISSION_FORCE_MODE
    // The DIP switch is not used (2026-12-07: SW4 read ON while it was off)
    mode = MISSION_FORCE_MODE;
    Serial.print(F("DIP switch ignored, mode fixed by the build: ")); Serial.println(mode);
#endif
    // Run log in EEPROM, except with on-the-go turns (that run saves its own log in the same area)
    if (mode == 6) elogDisable(); else elogEnable();
    elog.print(F("DIP ")); elog.println(mode);   // written once the log starts (hand signal)
    linePrintCalibration(Serial);
    linePrintCalibration(elog);
    unsigned long start = millis();

    switch (mode) {
    case 0: {                                // full run
        Serial.println(F("FULL RUN: 4x4 -> line -> 9x9. Start bottom-left of the 4x4 facing North."));
        if (!missionSmallAndLine(4)) { Serial.println(F("=== RUN STOPPED before the 9x9 ===")); return; }
        bool ok = missionMainMaze(true);
        Serial.print(F("Full run time: ")); Serial.print((millis() - start) / 1000.0f, 1);
        Serial.println(F(" s (from the hand signal)"));
        if (!ok) return;
        speedRuns(false);
        return;
    }
    case 1: {                                // line + 9x9
        Serial.println(F("LINE + 9x9: place the robot on the special cell facing the line, then hand signal."));
        waitForHandSignal();
        if (missionLine(false) != LINE_DONE_END) { Serial.println(F("=== RUN STOPPED before the 9x9 ===")); return; }
        if (!missionMainMaze(true)) return;
        speedRuns(false);
        return;
    }
    case 4:                                  // 9x9 only
        Serial.println(F("9x9 ONLY: place the robot on the end special cell facing the 9x9."));
        if (!missionMainMaze(false)) return;
        speedRuns(false);
        return;
    case 2:
        Serial.println(F("SPEED RUN: place the robot on the end special cell facing the 9x9."));
        speedRuns(false);
        return;
    case 6:
        Serial.println(F("SPEED RUN, on-the-go turns: place the robot on the end special cell facing the 9x9."));
        speedRuns(true);
        return;
    case 8: {                                // SW4: IR calibration by hand, on battery
        Serial.println(F("IR CALIBRATION: put the robot on the line board, hand signal, then slide it by"));
        Serial.println(F("hand for 8 s (LED on) so every sensor passes over white board, black line and"));
        Serial.println(F("black maze floor. LED: 3 slow blinks = saved, fast blinks = failed (try again)."));
        pinMode(LED_BUILTIN, OUTPUT);
        while (true) {
            waitForHandSignal();
            digitalWrite(LED_BUILTIN, HIGH);
            bool ok = lineCalibrateByHand();
            digitalWrite(LED_BUILTIN, LOW);
            delay(500);
            for (uint8_t i = 0; i < (ok ? 3 : 10); i++) {
                digitalWrite(LED_BUILTIN, HIGH); delay(ok ? 400 : 80);
                digitalWrite(LED_BUILTIN, LOW);  delay(ok ? 400 : 80);
            }
            Serial.println(ok ? F("Saved. Set the DIP switch back and press reset (or hand signal to redo).")
                              : F("Not saved. Hand signal to try again."));
        }
    }
    case 9:                                  // SW4 + SW1: forget the calibration
        lineEraseCalibration();
        Serial.println(F("IR calibration erased: config.h values from now on. Set the DIP switch back and press reset."));
        return;
    case 15:
        mazeErase(MAZE_SLOT_MAIN);
        mazeErase(MAZE_SLOT_SMALL);
        Serial.println(F("Both saved maps erased. Set the DIP switch back and press reset."));
        return;
    default:
        Serial.println(F("This DIP setting is not used. Set one from the list and press reset."));
        return;
    }
}

// Exit side of the 4x4 (the side the line leaves the special cell through), saved with the 4x4 map
static const int EXIT_DIR_ADDR = 3990;   // between the small-maze slot (3584 + 98) and IR_CAL_ADDR

static void saveExitDir(uint8_t dir) {
    elogHold();
    EEPROM.update(EXIT_DIR_ADDR, 'X');
    EEPROM.update(EXIT_DIR_ADDR + 1, dir);
    elogRelease();
}

static bool loadExitDir(uint8_t &dir) {
    elogHold();
    bool ok = EEPROM.read(EXIT_DIR_ADDR) == 'X';
    dir = EEPROM.read(EXIT_DIR_ADDR + 1);
    elogRelease();
    return ok && dir < 4;
}

// Distance from the 4x4 exit cell centre to the start of the line (lineSearchFoundCm), saved by
// the first quick fast run: the next quick runs drive most of it at QUICK_LINE_APPROACH_DUTY.
// 'L' 'D' + float. Only the quick fast runs read or write it.
static const int LINE_DIST_ADDR = 3992;  // after EXIT_DIR_ADDR (2 bytes), before IR_CAL_ADDR (4000)
static_assert(LINE_DIST_ADDR + 2 + sizeof(float) <= IR_CAL_ADDR, "line distance overlaps the IR calibration");

static void saveLineDist(float cm) {
    if (cm <= 0.0f || cm > LINE_SEARCH_MAX_CM) return;
    elogHold();
    EEPROM.update(LINE_DIST_ADDR, 'L');
    EEPROM.update(LINE_DIST_ADDR + 1, 'D');
    EEPROM.put(LINE_DIST_ADDR + 2, cm);
    elogRelease();
    Serial.print(F("Line start distance saved: ")); Serial.print(cm, 1); Serial.println(F(" cm"));
    elog.print(F("line dist saved ")); elog.println(cm, 1);
}

static bool loadLineDist(float &cm) {
    elogHold();
    bool ok = EEPROM.read(LINE_DIST_ADDR) == 'L' && EEPROM.read(LINE_DIST_ADDR + 1) == 'D';
    EEPROM.get(LINE_DIST_ADDR + 2, cm);
    elogRelease();
    return ok && cm > 0.0f && cm <= LINE_SEARCH_MAX_CM;   // also false for a NaN
}

// fastCm for runLineModeQuick: 0 (search slowly all the way) when no distance is saved
static float lineApproachCm() {
    float cm;
    if (!loadLineDist(cm)) return 0.0f;
    return max(0.0f, cm - LINE_APPROACH_MARGIN_CM);
}

// ---- The saved 9x9 map, kept in RAM for the fast runs ----
// Read from the EEPROM and planned ONCE, before the first hand signal (mainMapLoad). The 4x4 part of
// a fast run overwrites mazeMap / mazeRoute / mazeStart, so before each 9x9 part mainMapUse() copies
// the map back from RAM: no EEPROM read in the run (mazeLoad waits for the run log to drain, up to
// 2 s) and no second route planning. The on-the-go 9x9 drives mainRoute; goalRun() plans its own.
#define MAIN_ROUTE_MAX (OTG_MAX_TURNS + 1)   // longest route on-the-go can drive (+ a last turn on the goal)
static Maze mainMap;
static Move mainRoute[MAIN_ROUTE_MAX];
static int  mainRouteN = -1;                 // moves planned; > MAIN_ROUTE_MAX = too long for on-the-go

bool mainMapLoad() {
    mainMazeOptions();
    int n = -1;
    if (mazeLoad(mazeMap, MAZE_SLOT_MAIN) && mazeMap.goal() != MAZE_NO_CELL && mazeMap.size() == 9)
        n = planGoalRoute();
    if (n < 0) {
        Serial.println(F("No saved 9x9 map with a route to the white cell: do the mapping run first."));
        elog.println(F("FAST RUN: no saved 9x9 map"));
        return false;
    }
    mainMap    = mazeMap;
    mainRouteN = n;
    memcpy(mainRoute, mazeRoute, min(n, (int)MAIN_ROUTE_MAX) * sizeof(Move));
    return true;
}

void mainMapUse() {
    mainMazeOptions();
    mazeMap = mainMap;
}

const Move *mainRouteMoves() { return mainRoute; }
int         mainRouteCount() { return mainRouteN; }
bool        mainRouteFitsOtg() { return mainRouteN >= 0 && mainRouteN <= (int)MAIN_ROUTE_MAX; }

// ---- Fast run, 4x4 part (change here or with a build flag) ----
//   MISSION_OTG_4X4, MISSION_OTG_4X4_PROFILE: config.h section 0 (run profiles)
//   MISSION_START_CENTRE     0 = no centring in the start cell (place the axle on the cell centre,
//                            square to the cell), 1 = centre on the start cell walls first
#ifndef MISSION_START_CENTRE
#define MISSION_START_CENTRE 0
#endif

SmallRouteNote smallRouteNote;

// Drives mazeRoute (n moves) from the start cell with on-the-go turns. mazeCell, mazeHeading and
// headingRef are left as at the end of the route, so a turn after it goes the right way.
// refused = the route cannot be driven on-the-go; the robot has not moved.
// rollOutDuty > 0: the route does not stop on the exit cell centre, it returns there with the motors
// running at that duty (continuous fast run). Nothing is printed or logged then (it would stall the
// hand-over): the result goes into smallRouteNote for the report after the run.
static bool otgSmallRoute(int n, uint8_t profile, bool &refused, float rollOutDuty = 0.0f) {
    OtgParams p = otgProfileParams(profile);
    otgPrintParams(p);
    OtgRouteStart how;
    how.exitDuty = rollOutDuty;
    const OtgRouteResult &r = otgDriveRoute(mazeMap, mazeStart, DIR_NORTH, mazeRoute, n, p, how);
    const bool rolling = rollOutDuty > 0.0f && !r.aborted;
    if (!rolling) stopMotors();
    refused = r.aborted && r.legs == 0;
    if (refused) {
        Serial.print(F("4x4 on-the-go refused: ")); Serial.println(r.reason);
        return false;
    }
    smallRouteNote = {rolling, r.legsDone, r.legs, r.totalMs};
    if (!rolling) {
        otgPrintRouteResult(r);
        elog.print(F("OTG")); elog.print(p.profile);
        elog.print(F(" 4x4 ")); elog.print(r.aborted ? F("ABORTED: ") : F("ok"));
        if (r.aborted && r.reason) elog.print(r.reason);
        elog.print(F(", legs ")); elog.print(r.legsDone); elog.print('/'); elog.println(r.legs);
    }
    if (r.aborted) return false;

    while (n > 0 && mazeRoute[n - 1].cells == 0) n--;       // as otgDriveRoute does
    for (int i = 0; i < n; i++) {
        mazeHeading = (mazeHeading + mazeRoute[i].turn + 4) & 3;
        if (i > 0) headingRef += mazeRoute[i].turn * 90.0f;   // turn 0 was turnBy(): already in it
    }
    headingRef += r.finalBias;             // the heading the robot really held along the corridor
    mazeCell    = mazeMap.goal();
    if (!rolling) {                        // rolling: the exit is straight ahead, no wall to square on
        float f, l, rr;
        senseMedian(f, l, rr);
        if (f < FRONT_WALL_CM) alignToFrontWall();
    }
    return true;
}

// 4x4 part of the fast run: robot in the cell it started the mapping run from, SAME facing
// (that facing is "North" of the 4x4 map). Drives the known route to the exit cell and faces the
// exit. otgProfile 0 = stop-and-turn, 70 / 80 = on-the-go turns. true = there, facing the line.
// rollOutDuty > 0 (continuous fast run): if the route reaches the exit cell already heading out of
// the exit, it does not stop there: returns true with the motors running at that duty and
// *rolledOut = true. Otherwise (exit to the side, stop-and-turn fallback) as before, stopped.
bool smallMazeFast(uint8_t otgProfile, float rollOutDuty, bool *rolledOut) {
    if (rolledOut) *rolledOut = false;
    smallRouteNote.valid = false;
    uint8_t exitDir;
    if (!mazeLoad(mazeMap, MAZE_SLOT_SMALL) || mazeMap.goal() == MAZE_NO_CELL || !loadExitDir(exitDir)) {
        Serial.println(F("No saved 4x4 map with its exit: do the mapping run (DIP all off) first."));
        elog.println(F("FAST RUN: no 4x4 map"));
        return false;
    }
    driveOpt.whiteCheck = false;
    driveOpt.lineMarker = false;
    mazeOpt.size        = mazeMap.size();
    mazeOpt.startMiddle = true;
    mazeStart           = mazeMap.cellAt(mazeMap.size() / 2, mazeMap.size() / 2);
#if MISSION_START_CENTRE
    startOfRun();                          // same start centring as the mapping run
#else
    mazeCell    = mazeStart;
    mazeHeading = DIR_NORTH;
    mazeAbort   = false;
    if (gyroReady()) gyroCalibrate();
    gyroResetYaw();
    headingRef  = 0.0f;
#endif
    int n = planRoute(mazeMap, mazeStart, DIR_NORTH, mazeMap.goal(), mazeOpt.routeCost, mazeRoute, MAZE_MAX_CELLS);
    Serial.print(F("4x4 route start -> exit cell: ")); printRoute(mazeRoute, n, Serial);
    if (n < 0) return false;

    bool ok      = false;
    bool stopGo  = true;                   // drive it stop-and-turn
    bool rollOut = false;
    if (MISSION_OTG_4X4 && otgProfile) {
        if (rollOutDuty > 0.0f) {          // exit straight ahead at the end of the route?
            int m = n;
            while (m > 0 && mazeRoute[m - 1].cells == 0) m--;
            uint8_t h = DIR_NORTH;
            for (int i = 0; i < m; i++) h = (h + mazeRoute[i].turn + 4) & 3;
            rollOut = m > 0 && h == exitDir;
            Serial.println(rollOut ? F("4x4 exit straight ahead: rolls on into the line search")
                                   : F("4x4 exit not straight ahead: stops and turns to it"));
        }
        uint8_t profile = MISSION_OTG_4X4_PROFILE ? MISSION_OTG_4X4_PROFILE : otgProfile;
        ok = otgSmallRoute(n, profile, stopGo, rollOut ? rollOutDuty : 0.0f);   // stopGo = refused
    }
    if (rollOut && !stopGo && ok) {        // still moving, heading out of the exit: hand over at once
        ledSignal();                       // 4x4 exit special cell (4x4 -> line)
        if (rolledOut) *rolledOut = true;
        return true;
    }
    if (stopGo) {
        useSpeed(STOP_RUN_SPEED);
        ok = driveRoute(mazeRoute, n);
        useSpeed(SPEED_EXPLORE);
    }
    stopMotors();
    if (!ok) {
        Serial.println(F("4x4 route stopped (move went wrong or a wall not in the map)"));
        elog.println(F("FAST RUN: 4x4 route stopped"));
        return false;
    }
    faceDir(exitDir);
    stopMotors();
    ledSignal();                           // 4x4 exit special cell (4x4 -> line)
    elog.println(F("FAST RUN: at the 4x4 exit"));
    return true;
}

// 9x9 part with ON-THE-GO turns (lib/OtgTurn, the previous team's fast version: pivots on the
// inner wheel without stopping). profile = 70 (OtgTurnConfig70.h, cruise duty 70) or 80
// (OtgTurnConfig80.h, cruise duty 80), picked at run time.
// Robot centred on the end special cell facing North (missionLine did that). Same route as goalRun,
// planned once before the runs (mainMapLoad); the map in mazeMap (mainMapUse).
// The OTG EEPROM log (same area as the run log) is NOT written: the run log keeps working.
// Parameters printed once before the runs (fastRuns), not here.
void otgFastMaze(uint8_t profile) {
    if (!mainRouteFitsOtg()) {
        Serial.println(F("9x9 route too long for on-the-go turns"));
        elog.println(F("OTG 9x9 refused: route too long"));
        return;
    }
    mazeCell    = mazeStart;
    mazeHeading = DIR_NORTH;
    mazeAbort   = false;
    headingRef  = 0.0f;
    OtgParams p = otgProfileParams(profile);
    unsigned long t0 = millis();
    const OtgRouteResult &r = otgDriveRoute(mazeMap, mazeStart, DIR_NORTH, mainRoute, mainRouteN, p);
    stopMotors();
    otgMazeReport(r, p.profile, millis() - t0);
}

// Serial result + run log lines of a 9x9 on-the-go route (after the robot has stopped)
void otgMazeReport(const OtgRouteResult &r, uint8_t profile, unsigned long ms) {
    if (!r.aborted) ledSignal();           // reached the white goal cell
    otgPrintRouteResult(r);
    elog.print(F("OTG")); elog.print(profile);
    elog.print(F(" 9x9 ")); elog.print(r.aborted ? F("ABORTED: ") : F("AT THE GOAL"));
    if (r.aborted && r.reason) elog.print(r.reason);
    elog.print(F(", legs ")); elog.print(r.legsDone); elog.print('/'); elog.print(r.legs);
    elog.print(F(", ")); elog.print(ms / 1000.0f, 1); elog.println('s');
    if (r.aborted && r.reason == OTG_REASON_SAFETY) {   // what the sensor and the map said
        elog.print(F("safety: front ")); elog.print(r.frontAtStop, 1);
        elog.print(F(" expected ")); elog.print(r.corrAtStop, 1);
        elog.print(F(" along ")); elog.println(r.finalAlong, 1);
    }
    // How the run ended (heading lost / turn timeout / stall aborts: where and how far off)
    if (r.aborted) {
        elog.print(F("end: yawErr ")); elog.print(r.finalYawErr, 1);
        elog.print(F(" front "));      elog.print(r.frontAtStop, 1);
        elog.print(F(" along "));      elog.print(r.finalAlong, 1);
        elog.print('/');               elog.print(r.finalLegCm, 1);
        elog.print(F(" bias "));       elog.print(r.finalBias, 1);
        elog.print(F(" lastLegMin ")); elog.print(r.lastMinL10 / 10.0f, 1);
        elog.print('/');               elog.println(r.lastMinR10 / 10.0f, 1);
    }
    // One line per turn, for tuning without the cable:
    //   o = overshoot after the turn (deg), L/R = side readings at the turn start,
    //   m = closest left/right wall on the leg BEFORE the turn (cm),
    //   v = speed at the turn start (cm/s), p = where it started (cm from the leg start cell centre),
    //   y = heading error at the turn start (deg), l = sideways offset (cm, + = right),
    //   b = wall heading bias (deg), ms = turn time, c = front-wall correction ('F') or encoders only ('E')
    for (uint8_t i = 0; i < r.turns; i++) {
        const OtgTurnRecord &t = r.turn[i];
        elog.print('t'); elog.print(i + 1); elog.print(t.dir > 0 ? 'R' : 'L');
        elog.print(F(" o")); elog.print(t.over10 / 10.0f, 1);
        elog.print(F(" L")); elog.print(t.sideL, 1);
        elog.print(F(" R")); elog.print(t.sideR, 1);
        elog.print(F(" m")); elog.print(t.minL10 / 10.0f, 1);
        elog.print('/');     elog.print(t.minR10 / 10.0f, 1);
        elog.print(F(" v")); elog.print(t.vPivot);
        elog.print(F(" p")); elog.print(t.pivotAlong, 1);
        elog.print(F(" y")); elog.print(t.yawAtPivot, 1);
        elog.print(F(" l")); elog.print(t.lat10 / 10.0f, 1);
        elog.print(F(" b")); elog.print(t.bias10 / 10.0f, 1);
        elog.print(F(" ms")); elog.print(t.turnMs);
        elog.print(' ');     elog.print(t.src);
        elog.println(t.corrCm, 1);
    }
}

// Fast runs, one per hand signal. Never returns.
//   from4x4 = true : start in the 4x4 cell the mapping run started from, same facing
//                    -> 4x4 route -> exit (start special cell) -> line -> end cell -> 9x9 route
//   from4x4 = false: start on the start special cell facing the line -> line -> end cell -> 9x9
//   otgProfile     : 0 = stop-and-turn (goalRun), 70 / 80 = on-the-go turns at that profile
//                    (9x9, and the 4x4 part too: MISSION_OTG_4X4)
//   sideTurns      : false = no 90-turn sideways centring on the end special cell
__attribute__((noreturn)) static void fastRuns(bool from4x4, uint8_t otgProfile = 0, bool sideTurns = true) {
    if (!mainMapLoad()) while (true) {}    // 9x9 map + route, once (RAM copy for every run)
    printMaze(mazeMap, Serial);
    if (otgProfile) otgPrintParams(otgProfileParams(otgProfile));
    Serial.print(F("9x9: "));
    if (otgProfile) { Serial.print(F("on-the-go turns, profile ")); Serial.print(otgProfile); }
    else            Serial.print(F("stop-and-turn"));
    Serial.println(sideTurns ? F(", end cell turn centring ON") : F(", end cell turn centring OFF"));
    while (true) {
        Serial.println(from4x4
            ? F("FAST RUN: robot in the 4x4 cell where the mapping run started, SAME facing, then hand signal.")
            : F("FAST RUN: robot on the start special cell facing the line, then hand signal."));
        waitForHandSignal();
        unsigned long start = millis();
        elog.println(from4x4 ? F("FAST RUN from the 4x4 start") : F("FAST RUN from the line start"));
        if (otgProfile) { elog.print(F("9x9 on-the-go, profile ")); elog.println(otgProfile); }
        if (!sideTurns) elog.println(F("end cell turn centring off"));
        if (from4x4 && !smallMazeFast(otgProfile)) { Serial.println(F("=== FAST RUN STOPPED in the 4x4 ===")); continue; }
        if (missionLine(false, sideTurns) != LINE_DONE_END) { Serial.println(F("=== FAST RUN STOPPED on the line ===")); continue; }
        mainMapUse();                      // 9x9 map back from RAM (the 4x4 part used mazeMap)
        if (otgProfile) otgFastMaze(otgProfile); else goalRun(true);
        stopMotors();
        Serial.print(F("Fast run total (line + maze): ")); Serial.print((millis() - start) / 1000.0f, 1);
        Serial.println(F(" s"));
        elog.print(F("fast run total ")); elog.print((millis() - start) / 1000.0f, 1); elog.println('s');
    }
}

// QUICK fast runs (mission_run DIP setting 9 = SW1+SW4, 9x9 on-the-go 70), one per hand signal. Never returns. Start in the 4x4 cell the
// mapping run started from (same saved maps as fastRuns(true, ...)), 4x4 part as in fastRuns, then the
// quick special cell handling (config.h QUICK_*): fast approach to the line over the saved line
// distance, quick line mode, quick end cell centring (no 90-degree side centring).
// The first quick run has nothing saved: it searches slowly, and saves the line distance and the
// line length after the 9x9 part; the next quick runs use them.
__attribute__((noreturn)) static void fastRunsQuick(uint8_t otgProfile) {
    if (!mainMapLoad()) while (true) {}    // 9x9 map + route, once (RAM copy for every run)
    printMaze(mazeMap, Serial);
    if (otgProfile) otgPrintParams(otgProfileParams(otgProfile));
    Serial.print(F("QUICK 9x9: "));
    if (otgProfile) { Serial.print(F("on-the-go turns, profile ")); Serial.println(otgProfile); }
    else            Serial.println(F("stop-and-turn"));
    while (true) {
        quickPrefetch();                       // the saved line length, read before the run starts
        float fastCm = lineApproachCm();
        if (fastCm > 0.0f) { Serial.print(F("Line approach: first ")); Serial.print(fastCm, 1); Serial.println(F(" cm fast")); }
        else Serial.println(F("No line distance saved: this run searches slowly and saves it"));
        Serial.println(F("QUICK FAST RUN: robot in the 4x4 cell where the mapping run started, SAME facing, then hand signal."));
        waitForHandSignal();
        unsigned long start = millis();
        elog.println(F("QUICK FAST RUN from the 4x4 start"));
        if (otgProfile) { elog.print(F("9x9 on-the-go, profile ")); elog.println(otgProfile); }
        if (!smallMazeFast(otgProfile)) { Serial.println(F("=== FAST RUN STOPPED in the 4x4 ===")); continue; }
        LineModeResult lr = missionLineQuick(fastCm);
        // Nothing saved yet: this run measured the line distance
        float lineCm = (fastCm <= 0.0f) ? lineSearchFoundCm() : -1.0f;
        if (lr != LINE_DONE_END) { saveLineDist(lineCm); Serial.println(F("=== FAST RUN STOPPED on the line ===")); continue; }
        float lineLenRun = lineFollowedCm();   // distance followed on the line, this run
        mainMapUse();                          // 9x9 map back from RAM (the 4x4 part used mazeMap)
        if (otgProfile) otgFastMaze(otgProfile); else goalRun(true);
        stopMotors();
        saveLineDist(lineCm);                  // after the 9x9: the EEPROM writes do not hold up the run
        if (quickLenCm <= 0.0f) saveLineLen(lineLenRun);
        Serial.print(F("Quick fast run total (line + maze): ")); Serial.print((millis() - start) / 1000.0f, 1);
        Serial.println(F(" s"));
        elog.print(F("quick fast run total ")); elog.print((millis() - start) / 1000.0f, 1); elog.println('s');
    }
}

// mission_run DIP settings (value = SW4 SW3 SW2 SW1, SW1 = bit 0). Any other value does nothing.
enum : uint8_t {
    RUN_MAPPING       = 1,    // SW1
    RUN_FAST_STOP     = 2,    // SW2
    RUN_FAST_OTG70    = 5,    // SW1+SW3
    RUN_FAST_OTG80    = 6,    // SW2+SW3
    RUN_FAST_OTG70_NC = 8,    // SW4
    RUN_FAST_QUICK70  = 9,    // SW1+SW4
    RUN_FAST_FLOW70   = 10,   // SW2+SW4: continuous, no stop at the special cells (MissionFlow)
    RUN_FAST_FLOW3    = 3,    // SW1+SW2: as 10, on-the-go 80 (config.h FLOW_RUN_PROFILE_FAST)
    RUN_FAST_FLOW60   = 4,    // SW3: as 10, on-the-go 60 (config.h FLOW_RUN_PROFILE_SLOW)
    RUN_FAST_FLOW60L  = 12,   // SW3+SW4: as 4, and the line at duty 60 (config.h FLOW_LINE_BASE_DUTY_SLOW)
    RUN_FAST_FLOWTUNE = 7,    // SW1+SW2+SW3: as 10, line speed / PID from config.h FLOW_TUNE_* (for tuning the line)
    RUN_ERASE_ALL     = 15    // all on
};

static const __FlashStringHelper *runName(uint8_t mode) {
    switch (mode) {
    case RUN_MAPPING:       return F("MAPPING RUN");
    case RUN_FAST_STOP:     return F("FAST RUN, stop-and-turn");
    case RUN_FAST_OTG70:    return F("FAST RUN, 9x9 on-the-go 70");
    case RUN_FAST_OTG80:    return F("FAST RUN, 9x9 on-the-go 80");
    case RUN_FAST_OTG70_NC: return F("FAST RUN, 9x9 on-the-go 70, no end cell turn centring");
    case RUN_FAST_QUICK70:  return F("QUICK FAST RUN, quick special cells, 9x9 on-the-go 70");
    case RUN_FAST_FLOW70:   return F("FLOW FAST RUN, no stop at the special cells, on-the-go 70");
    case RUN_FAST_FLOW3:    return F("FAST3 FLOW RUN, no stop at the special cells, on-the-go 80");
    case RUN_FAST_FLOW60:   return F("FLOW FAST RUN, no stop at the special cells, on-the-go 60");
    case RUN_FAST_FLOW60L:  return F("FLOW FAST RUN, no stop at the special cells, on-the-go 60, line duty 60");
    case RUN_FAST_FLOWTUNE: return F("FLOW FAST RUN, line tuning (config.h FLOW_TUNE_*)");
    case RUN_ERASE_ALL:     return F("ERASE EEPROM (maps, run log, calibration, saved distances)");
    default:                return F("not used - robot stays still");
    }
}

// Whole EEPROM back to 0xFF (blank): both maps, the run log / OTG log, exit direction, line
// distance and length, IR calibration. Only changed bytes are written (3.4 ms each, so up to ~14 s).
// The run log must not be enabled here (elogEnable() not called on this path).
static void eraseWholeEeprom() {
    Serial.println(F("Erasing the whole EEPROM - keep the power on until the LED goes off..."));
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);
    for (int a = 0; a <= E2END; a++) {
        EEPROM.update(a, 0xFF);
        if ((a & 511) == 511) { Serial.print(F("  ")); Serial.print((a + 1) / 41); Serial.println('%'); }
    }
    int bad = 0;
    for (int a = 0; a <= E2END; a++) if (EEPROM.read(a) != 0xFF) bad++;
    digitalWrite(LED_BUILTIN, LOW);
    if (bad) { Serial.print(F("=== ERASE FAILED: ")); Serial.print(bad); Serial.println(F(" bytes not blank ===")); }
    else     Serial.println(F("=== EEPROM ERASED: no maps, no logs, no calibration. Set the DIP switch and press reset. ==="));
}

void missionRunMain() {
    modeBegin();
    uint8_t mode = modeReadStable();
    Serial.print(F("DIP: "));
    for (uint8_t i = 0; i < 4; i++) {
        Serial.print(F("SW")); Serial.print(i + 1);
        Serial.print((mode & (1 << i)) ? F("=on  ") : F("=off "));
    }
    Serial.print(F("-> setting ")); Serial.print(mode); Serial.print(F(": ")); Serial.println(runName(mode));

    if (mode == RUN_ERASE_ALL) { eraseWholeEeprom(); return; }   // before elogEnable: nothing else writes
    bool used = mode == RUN_MAPPING || mode == RUN_FAST_STOP || mode == RUN_FAST_OTG70 ||
                mode == RUN_FAST_OTG80 || mode == RUN_FAST_OTG70_NC || mode == RUN_FAST_QUICK70 ||
                mode == RUN_FAST_FLOW70 || mode == RUN_FAST_FLOW3 || mode == RUN_FAST_FLOW60 || mode == RUN_FAST_FLOW60L ||
                mode == RUN_FAST_FLOWTUNE;
    if (!used) {
        Serial.println(F("Settings: SW1 = mapping, SW2 = fast stop-and-turn, SW1+SW3 = fast OTG 70,"));
        Serial.println(F("SW2+SW3 = fast OTG 80, SW4 = fast OTG 70 no end cell centring,"));
        Serial.println(F("SW1+SW4 = quick fast OTG 70, SW2+SW4 = flow fast OTG 70 (no stop at the special cells), SW3 = flow fast OTG 60, SW3+SW4 = flow fast OTG 60 + line duty 60, SW1+SW2+SW3 = flow fast, line tuning values,"));
        Serial.println(F("all on = erase EEPROM."));
        Serial.println(F("Set one and press reset."));
        return;
    }

    elogEnable();
    elog.print(F("DIP setting ")); elog.println(mode);
    linePrintCalibration(Serial);
    linePrintCalibration(elog);

    switch (mode) {
    case RUN_MAPPING: {
        Serial.println(F("MAPPING RUN: 4x4 -> line -> whole 9x9. Robot in any 4x4 cell, any facing."));
        unsigned long start = millis();
        bool small = missionSmallMaze(4, false);
        if (small && mazeExitStart) saveExitDir(mazeExitDir);   // the fast run drives back to this exit
        if (!small || missionLine(!mazeExitStart) != LINE_DONE_END) {
            Serial.println(F("=== RUN STOPPED before the 9x9 ==="));
            return;
        }
        bool ok = missionMainMaze(true, true);
        Serial.print(F("Mapping run time: ")); Serial.print((millis() - start) / 1000.0f, 1); Serial.println(F(" s"));
        elog.print(F("mapping run time ")); elog.print((millis() - start) / 1000); elog.println('s');
        if (!ok) { Serial.println(F("=== MAPPING FAILED ===")); return; }
        Serial.println(F("=== MAPS SAVED. Fast run: set SW2 (or an on-the-go setting), robot back in its 4x4 start cell, same facing, press reset. ==="));
        return;
    }
    case RUN_FAST_STOP:     fastRuns(true);            // 4x4 start cell -> line -> 9x9, stop-and-turn
    // Profiles: config.h section 0 (run profiles)
    case RUN_FAST_OTG70:    fastRuns(true, OTG_RUN_PROFILE);          // same, 9x9 on-the-go
    case RUN_FAST_OTG80:    fastRuns(true, OTG_RUN_PROFILE_FAST);     // same, faster on-the-go profile
    case RUN_FAST_OTG70_NC: fastRuns(true, OTG_RUN_PROFILE, false);   // no 90-turn centring on the end cell
    case RUN_FAST_QUICK70:  fastRunsQuick(OTG_RUN_PROFILE);           // quick special cells (config.h QUICK_*)
    case RUN_FAST_FLOW70:   fastRunsFlow(FLOW_RUN_PROFILE, FLOW_LINE_BASE_DUTY);        // continuous (MissionFlow.h)
    case RUN_FAST_FLOW3:    fastRunsFlow(FLOW_RUN_PROFILE_FAST, FLOW_LINE_BASE_DUTY);   // as 10, faster profile
    case RUN_FAST_FLOW60:   fastRunsFlow(FLOW_RUN_PROFILE_SLOW, FLOW_LINE_BASE_DUTY);   // as 10, slower profile (60)
    case RUN_FAST_FLOW60L:  fastRunsFlow(FLOW_RUN_PROFILE_SLOW, FLOW_LINE_BASE_DUTY_SLOW, FLOW_LINE_CORNER_DUTY_SLOW);   // as 4, line duty 60
    case RUN_FAST_FLOWTUNE: {
        lineSetGains(FLOW_TUNE_LINE_KP, FLOW_TUNE_LINE_KD);
        Serial.print(F("LINE TUNE: base ")); Serial.print(FLOW_TUNE_LINE_BASE_DUTY, 1);
        Serial.print(F(" corner ")); Serial.print(FLOW_TUNE_LINE_CORNER_DUTY, 1);
        Serial.print(F(" slowErr ")); Serial.print(FLOW_TUNE_LINE_SLOW_ERROR);
        Serial.print(F(" kp ")); Serial.print(FLOW_TUNE_LINE_KP, 4);
        Serial.print(F(" kd ")); Serial.println(FLOW_TUNE_LINE_KD, 4);
        elog.print(F("LINE TUNE base ")); elog.print(FLOW_TUNE_LINE_BASE_DUTY, 1);
        elog.print(F(" corner ")); elog.print(FLOW_TUNE_LINE_CORNER_DUTY, 1);
        elog.print(F(" slowErr ")); elog.print(FLOW_TUNE_LINE_SLOW_ERROR);
        elog.print(F(" kp ")); elog.print(FLOW_TUNE_LINE_KP, 4);
        elog.print(F(" kd ")); elog.println(FLOW_TUNE_LINE_KD, 4);
        fastRunsFlow(FLOW_TUNE_PROFILE, FLOW_TUNE_LINE_BASE_DUTY, FLOW_TUNE_LINE_CORNER_DUTY, FLOW_TUNE_LINE_SLOW_ERROR);
    }
    default: return;
    }
}

// ---- Competition entry from the line start (no 4x4): mapping run / fast run ----
// DIP (read at reset; SW4 is ignored - it read ON by itself on 2026-12-07):
//   SW1 SW2 SW3 all off  MAPPING RUN: line -> end special cell -> map the WHOLE 9x9 -> shortest
//                        route to the white cell planned, robot drives to the white cell, map saved
//   SW1 on               FAST RUN: line -> end special cell -> shortest route to the white cell at
//                        fast speed (needs the saved map). Hand signal again = another fast run.
//   SW3 on               9x9 full mapping only, robot placed on the end special cell facing the 9x9
//   SW1 SW2 SW3 all on   erase the saved 9x9 map
// Both runs start on the START special cell (the 4x4 exit), facing along the line.
void missionLineMain() {
    modeBegin();
    uint8_t raw  = modeReadStable();
    uint8_t mode = raw & 0x07;
    Serial.print(F("DIP: ")); modePrint(raw);
    Serial.print(F("SW4 ignored -> setting ")); Serial.println(mode);
    elogEnable();
    elog.print(F("DIP ")); elog.print(raw); elog.print(F(" -> ")); elog.println(mode);
    linePrintCalibration(Serial);
    linePrintCalibration(elog);

    switch (mode) {
    case 0: {
        Serial.println(F("MAPPING RUN: place the robot on the start special cell facing the line, hand signal."));
        waitForHandSignal();
        unsigned long start = millis();
        if (missionLine(false) != LINE_DONE_END) { Serial.println(F("=== RUN STOPPED before the 9x9 ===")); return; }
        bool ok = missionMainMaze(true, true);
        Serial.print(F("Mapping run time: ")); Serial.print((millis() - start) / 1000.0f, 1); Serial.println(F(" s"));
        elog.print(F("mapping run time ")); elog.print((millis() - start) / 1000); elog.println('s');
        Serial.println(ok ? F("=== MAP SAVED. For the fast run: SW1 on, reset, robot on the line start. ===")
                          : F("=== MAPPING FAILED ==="));
        return;
    }
    case 1: {
        mainMazeOptions();
        if (!mazeLoad(mazeMap, MAZE_SLOT_MAIN) || mazeMap.goal() == MAZE_NO_CELL || mazeMap.size() != 9) {
            Serial.println(F("No saved 9x9 map with a goal: do the mapping run first (SW1-SW3 off)."));
            elog.println(F("FAST RUN: no saved 9x9 map"));
            return;
        }
        Serial.println(F("FAST RUN: saved map (goalRun plans and prints the route each run):"));
        printMaze(mazeMap, Serial);
        while (true) {
            Serial.println(F("Place the robot on the start special cell facing the line, then hand signal."));
            waitForHandSignal();
            unsigned long start = millis();
            elog.println(F("FAST RUN"));
            if (missionLine(false) != LINE_DONE_END) { Serial.println(F("=== FAST RUN STOPPED on the line ===")); continue; }
            goalRun(true);
            stopMotors();
            Serial.print(F("Fast run total (line + maze): ")); Serial.print((millis() - start) / 1000.0f, 1);
            Serial.println(F(" s"));
            elog.print(F("fast run total ")); elog.print((millis() - start) / 1000.0f, 1); elog.println('s');
        }
    }
    case 4:
        Serial.println(F("9x9 FULL MAPPING ONLY: place the robot on the end special cell facing the 9x9."));
        missionMainMaze(false, true);
        return;
    case 7:
        mazeErase(MAZE_SLOT_MAIN);
        Serial.println(F("Saved 9x9 map erased. Set the DIP switch back and press reset."));
        return;
    default:
        Serial.println(F("This DIP setting is not used here (SW1-SW3: all off = mapping, SW1 = fast run)."));
        return;
    }
}
