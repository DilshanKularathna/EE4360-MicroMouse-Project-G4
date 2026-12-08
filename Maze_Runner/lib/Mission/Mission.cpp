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

#ifndef MISSION_MAP_SPEED
#define MISSION_MAP_SPEED SPEED_MAP   // mapping speed row (config.h)
#endif

bool missionSmallMaze(uint8_t size, bool patternStop) {
    Serial.println(F("=== STAGE 1: small maze, until the special cell ==="));
    driveOpt.whiteCheck  = false;          // no white goal cell in the small maze
    driveOpt.lineMarker  = true;           // watch for the special cell during every move
    // patternStop false: the special cell is only the maze exit (method A, map); the IR array
    // just counts white floor per cell (method B, log). 2026-12-07 18:07: the pattern fired on
    // the 4x4 floor in a wrong cell (5,4) and the run ended at the line stage.
    driveOpt.markerStop  = patternStop;
    // The start corner and facing are not fixed (2026-12-07: started facing a wall, and with the
    // maze to the left): map on a grid of 2*size-1 with the robot in the middle, so the 4x4 fits
    // around it whichever way it lies. The cells outside the real maze stay behind its walls.
    mazeOpt.size          = min(2 * size - 1, (int)MAZE_MAX_SIZE);
    mazeOpt.startMiddle   = true;
    mazeOpt.stopAtMarker  = true;
    mazeOpt.proveShortest = false;
    mazeOpt.storeSlot     = MAZE_SLOT_SMALL;

    elog.println(F("STAGE 1: small maze"));
    useSpeed(MISSION_MAP_SPEED);
    bool ok = exploreMaze();
    useSpeed(SPEED_EXPLORE);
    driveOpt.markerStop = true;
    stopMotors();
    if (!ok) Serial.println(F("STAGE 1 FAILED: special cell not reached (or map not saved)"));
    elog.println(ok ? F("STAGE 1 ok") : F("STAGE 1 FAILED"));
    return ok;
}

LineModeResult missionLine(bool finishMarker, bool sideTurns, float fastCm) {
    Serial.println(F("=== STAGE 2: line following ==="));
    elog.println(F("STAGE 2: line"));
    driveOpt.lineMarker = false;           // turns must not reset the marker bands (centring)
    LineModeResult r = runLineMode(finishMarker, nullptr, fastCm);
    stopMotors();
    lineModePending     = false;
    Serial.print(F("STAGE 2 result: ")); Serial.println(lineModeResultName(r));
    elog.print(F("STAGE 2 result: ")); elog.print(lineModeResultName(r));
    elog.print(F(", stack free ")); elog.println(elogStackFree());
    if (r == LINE_DONE_END) missionCentreEndCell(sideTurns);
    // Where the time went (line mode + centring): one line on Serial and in the run log
    phasePrint(Serial);
    phasePrint(elog);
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
    phaseMark(F("settle"));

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
    phaseMark(F("skew"));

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
    phaseMark(F("fwd"));

    // 3) Sideways: both side walls nearly equal = already centred, no turns. Otherwise turn to
    //    the left wall, set the distance with the front sensor, turn back (the on-the-go fast run
    //    has little room to correct a sideways error on its first leg).
    float f, l, r;
    senseMedian(f, l, r);
    bool  bothWalls = l >= 0 && l < WALL_THRESHOLD && r >= 0 && r < WALL_THRESHOLD;
    float side      = (l - r) / 2.0f;      // + = robot right of the centre
    phaseMark(F("walls"));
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
    phaseMark(F("side"));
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
#ifndef MISSION_PROVE_ROUTE
#define MISSION_PROVE_ROUTE 1
#endif
#ifndef MISSION_FAST_BACKTRACK
#define MISSION_FAST_BACKTRACK 1
#endif

#ifndef MISSION_GOAL_SPEED
#define MISSION_GOAL_SPEED SPEED_FAST3   // speed run row (as env:maze_explore)
#endif

bool missionMainMaze(bool fromLine, bool exploreAll) {
    Serial.println(F("=== STAGE 3: 9x9 maze, until the white cell ==="));
    driveOpt.whiteCheck   = true;          // goal = white cell
    driveOpt.lineMarker   = false;
    mazeOpt.size          = 9;
    mazeOpt.fixedGoal     = MAZE_NO_CELL;
    mazeOpt.stopAtMarker  = false;
    mazeOpt.proveShortest = false;         // as env:maze_explore (MAP_PROVE_SHORTEST=0)
    mazeOpt.goalSpeed     = &MISSION_GOAL_SPEED;
    mazeOpt.storeSlot     = MAZE_SLOT_MAIN;
    mazeOpt.fromLine      = fromLine;
    mazeOpt.startMiddle   = false;         // 9x9: start = bottom-left (the end special cell)
    mazeOpt.startNotGoal  = true;          // start = end special cell, white strip under the array
    mazeOpt.exploreAll    = exploreAll;
    mazeOpt.driveToGoal   = false;         // mapping ends where the last cell was mapped, map saved
#if MISSION_PROVE_ROUTE
    mazeOpt.exploreAll    = false;         // map only until the fastest route is proven
    mazeOpt.proveShortest = true;
    mazeOpt.proveByRoute  = true;          // usefulUnvisited needs ~2.6 KB of stack: too much here
#endif
    mazeOpt.fastBacktrack = MISSION_FAST_BACKTRACK;

    elog.println(exploreAll ? F("STAGE 3: 9x9 maze, full mapping") : F("STAGE 3: 9x9 maze"));
    useSpeed(MISSION_MAP_SPEED);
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
    mazeOpt.goalSpeed     = &MISSION_GOAL_SPEED;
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
// the mapping run: the fast run drives most of it at LINE_APPROACH_DUTY. 'L' 'D' + float.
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

// fastCm for runLineMode: 0 (search slowly all the way) when no distance is saved
static float lineApproachCm() {
    float cm;
    if (!loadLineDist(cm)) return 0.0f;
    return max(0.0f, cm - LINE_APPROACH_MARGIN_CM);
}

// Saved 9x9 map usable for a fast run? (leaves it loaded)
static bool mainMapReady() {
    mainMazeOptions();
    if (mazeLoad(mazeMap, MAZE_SLOT_MAIN) && mazeMap.goal() != MAZE_NO_CELL && mazeMap.size() == 9 &&
        planGoalRoute() >= 0) return true;
    Serial.println(F("No saved 9x9 map with a route to the white cell: do the mapping run first."));
    elog.println(F("FAST RUN: no saved 9x9 map"));
    return false;
}

// ---- Fast run, 4x4 part (change here or with a build flag) ----
//   MISSION_OTG_4X4          1 = in the on-the-go settings the 4x4 is also driven with on-the-go
//                            turns, 0 = 4x4 stop-and-turn at MISSION_GOAL_SPEED
//   MISSION_OTG_4X4_PROFILE  0 = same profile as the 9x9, 70 or 80 = this one for the 4x4
//   MISSION_START_CENTRE     0 = no centring in the start cell (place the axle on the cell centre,
//                            square to the cell), 1 = centre on the start cell walls first
#ifndef MISSION_OTG_4X4
#define MISSION_OTG_4X4 1
#endif
#ifndef MISSION_OTG_4X4_PROFILE
#define MISSION_OTG_4X4_PROFILE 0
#endif
#ifndef MISSION_START_CENTRE
#define MISSION_START_CENTRE 0
#endif

// Drives mazeRoute (n moves) from the start cell with on-the-go turns. mazeCell, mazeHeading and
// headingRef are left as at the end of the route, so a turn after it goes the right way.
// refused = the route cannot be driven on-the-go; the robot has not moved.
static bool otgSmallRoute(int n, uint8_t profile, bool &refused) {
    OtgParams p = otgProfileParams(profile);
    otgPrintParams(p);
    const OtgRouteResult &r = otgDriveRoute(mazeMap, mazeStart, DIR_NORTH, mazeRoute, n, p);
    stopMotors();
    refused = r.aborted && r.legs == 0;
    if (refused) {
        Serial.print(F("4x4 on-the-go refused: ")); Serial.println(r.reason);
        return false;
    }
    otgPrintRouteResult(r);
    elog.print(F("OTG")); elog.print(p.profile);
    elog.print(F(" 4x4 ")); elog.print(r.aborted ? F("ABORTED: ") : F("ok"));
    if (r.aborted && r.reason) elog.print(r.reason);
    elog.print(F(", legs ")); elog.print(r.legsDone); elog.print('/'); elog.println(r.legs);
    if (r.aborted) return false;

    while (n > 0 && mazeRoute[n - 1].cells == 0) n--;       // as otgDriveRoute does
    for (int i = 0; i < n; i++) {
        mazeHeading = (mazeHeading + mazeRoute[i].turn + 4) & 3;
        if (i > 0) headingRef += mazeRoute[i].turn * 90.0f;   // turn 0 was turnBy(): already in it
    }
    headingRef += r.finalBias;             // the heading the robot really held along the corridor
    mazeCell    = mazeMap.goal();
    float f, l, rr;
    senseMedian(f, l, rr);
    if (f < FRONT_WALL_CM) alignToFrontWall();
    return true;
}

// 4x4 part of the fast run: robot in the cell it started the mapping run from, SAME facing
// (that facing is "North" of the 4x4 map). Drives the known route to the exit cell and faces the
// exit. otgProfile 0 = stop-and-turn, 70 / 80 = on-the-go turns. true = there, facing the line.
static bool smallMazeFast(uint8_t otgProfile) {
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
    if (MISSION_OTG_4X4 && otgProfile) {
        uint8_t profile = MISSION_OTG_4X4_PROFILE ? MISSION_OTG_4X4_PROFILE : otgProfile;
        ok = otgSmallRoute(n, profile, stopGo);   // stopGo = refused
    }
    if (stopGo) {
        useSpeed(MISSION_GOAL_SPEED);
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
    elog.println(F("FAST RUN: at the 4x4 exit"));
    return true;
}

// 9x9 part with ON-THE-GO turns (lib/OtgTurn, the previous team's fast version: pivots on the
// inner wheel without stopping). profile = 70 (OtgTurnConfig70.h, cruise duty 70) or 80
// (OtgTurnConfig80.h, cruise duty 80), picked at run time.
// Robot centred on the end special cell facing North (missionLine did that). Same route as goalRun.
// The OTG EEPROM log (same area as the run log) is NOT written: the run log keeps working.
static void otgFastMaze(uint8_t profile) {
    int n = planGoalRoute();
    if (n < 0) return;
    mazeCell    = mazeStart;
    mazeHeading = DIR_NORTH;
    mazeAbort   = false;
    headingRef  = 0.0f;
    OtgParams p = otgProfileParams(profile);
    otgPrintParams(p);
    unsigned long t0 = millis();
    const OtgRouteResult &r = otgDriveRoute(mazeMap, mazeStart, DIR_NORTH, mazeRoute, n, p);
    stopMotors();
    otgPrintRouteResult(r);
    elog.print(F("OTG")); elog.print(p.profile);
    elog.print(F(" 9x9 ")); elog.print(r.aborted ? F("ABORTED: ") : F("AT THE GOAL"));
    if (r.aborted && r.reason) elog.print(r.reason);
    elog.print(F(", legs ")); elog.print(r.legsDone); elog.print('/'); elog.print(r.legs);
    elog.print(F(", ")); elog.print((millis() - t0) / 1000.0f, 1); elog.println('s');
    // One short line per turn, for tuning without the cable: o = overshoot (deg), L/R = side
    // readings at the turn record, m = closest left/right wall on the leg after it (cm)
    for (uint8_t i = 0; i < r.turns; i++) {
        const OtgTurnRecord &t = r.turn[i];
        elog.print('t'); elog.print(i + 1); elog.print(t.dir > 0 ? 'R' : 'L');
        elog.print(F(" o")); elog.print(t.over10 / 10.0f, 1);
        elog.print(F(" L")); elog.print(t.sideL, 1);
        elog.print(F(" R")); elog.print(t.sideR, 1);
        elog.print(F(" m")); elog.print(t.minL10 / 10.0f, 1);
        elog.print('/');     elog.println(t.minR10 / 10.0f, 1);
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
    if (!mainMapReady()) while (true) {}
    printMaze(mazeMap, Serial);
    Serial.print(F("9x9: "));
    if (otgProfile) { Serial.print(F("on-the-go turns, profile ")); Serial.print(otgProfile); }
    else            Serial.print(F("stop-and-turn"));
    Serial.println(sideTurns ? F(", end cell turn centring ON") : F(", end cell turn centring OFF"));
    while (true) {
        // From the 4x4 the line search starts on the exit cell centre, like in the mapping run:
        // the saved line distance holds. Placed by hand (from4x4 false) it does not: search slowly.
        float fastCm = from4x4 ? lineApproachCm() : 0.0f;
        if (from4x4) {
            if (fastCm > 0.0f) { Serial.print(F("Line approach: first ")); Serial.print(fastCm, 1); Serial.println(F(" cm fast")); }
            else Serial.println(F("No line distance saved: this run searches slowly and saves it"));
        }
        Serial.println(from4x4
            ? F("FAST RUN: robot in the 4x4 cell where the mapping run started, SAME facing, then hand signal.")
            : F("FAST RUN: robot on the start special cell facing the line, then hand signal."));
        waitForHandSignal();
        unsigned long start = millis();
        elog.println(from4x4 ? F("FAST RUN from the 4x4 start") : F("FAST RUN from the line start"));
        if (otgProfile) { elog.print(F("9x9 on-the-go, profile ")); elog.println(otgProfile); }
        if (!sideTurns) elog.println(F("end cell turn centring off"));
        if (from4x4 && !smallMazeFast(otgProfile)) { Serial.println(F("=== FAST RUN STOPPED in the 4x4 ===")); continue; }
        LineModeResult lr = missionLine(false, sideTurns, fastCm);
        // No distance saved yet (e.g. maps from older firmware): this run measured it
        float lineCm = (from4x4 && fastCm <= 0.0f) ? lineSearchFoundCm() : -1.0f;
        if (lr != LINE_DONE_END) { saveLineDist(lineCm); Serial.println(F("=== FAST RUN STOPPED on the line ===")); continue; }
        if (!mainMapReady()) continue;
        if (otgProfile) otgFastMaze(otgProfile); else goalRun(true);
        stopMotors();
        saveLineDist(lineCm);                  // after the 9x9: the EEPROM write does not hold up the run
        Serial.print(F("Fast run total (line + maze): ")); Serial.print((millis() - start) / 1000.0f, 1);
        Serial.println(F(" s"));
        elog.print(F("fast run total ")); elog.print((millis() - start) / 1000.0f, 1); elog.println('s');
    }
}

// SW4 read ON by itself on 2026-12-07 (it was off). It is used again for the extra fast runs
// (settings 8-11). If it misreads again, build with -DMISSION_IGNORE_SW4=1: settings 0-7 only.
#ifndef MISSION_IGNORE_SW4
#define MISSION_IGNORE_SW4 0
#endif

void missionRunMain() {
    modeBegin();
    uint8_t raw  = modeReadStable();
    uint8_t mode = MISSION_IGNORE_SW4 ? (raw & 0x07) : raw;
    Serial.print(F("DIP: ")); modePrint(raw);
    Serial.print(MISSION_IGNORE_SW4 ? F("SW4 ignored -> setting ") : F("setting ")); Serial.println(mode);
    elogEnable();
    elog.print(F("DIP ")); elog.print(raw); elog.print(F(" -> ")); elog.println(mode);
    linePrintCalibration(Serial);
    linePrintCalibration(elog);

    switch (mode) {
    case 0: {
        Serial.println(F("MAPPING RUN: 4x4 -> line -> whole 9x9. Robot in any 4x4 cell, any facing, hand signal."));
        unsigned long start = millis();
        bool small = missionSmallMaze(4, false);
        if (small && mazeExitStart) saveExitDir(mazeExitDir);   // the fast run drives back to this exit
        if (!small || missionLine(!mazeExitStart) != LINE_DONE_END) {
            Serial.println(F("=== RUN STOPPED before the 9x9 ==="));
            return;
        }
        // Searched from the exit cell centre (as the fast run): remember where the line was. Saved
        // after the 9x9, so the EEPROM write does not hold up the run.
        float lineCm = mazeExitStart ? lineSearchFoundCm() : -1.0f;
        bool ok = missionMainMaze(true, true);
        saveLineDist(lineCm);
        Serial.print(F("Mapping run time: ")); Serial.print((millis() - start) / 1000.0f, 1); Serial.println(F(" s"));
        elog.print(F("mapping run time ")); elog.print((millis() - start) / 1000); elog.println('s');
        if (!ok) { Serial.println(F("=== MAPPING FAILED ===")); return; }
        Serial.println(F("=== MAPS SAVED. Fast run: robot back in its 4x4 start cell, same facing, hand signal (or SW1 + reset). ==="));
        fastRuns(true);
    }
    case 1:                                  // SW1: fast run from the 4x4 start cell
        fastRuns(true);
    case 3:                                  // SW1+SW2: fast run from the line start (4x4 skipped)
        fastRuns(false);
    case 5:                                  // SW1+SW3: fast run from the 4x4 start, 9x9 on-the-go, profile 70
        fastRuns(true, 70);
    case 6:                                  // SW2+SW3: fast run from the 4x4 start, 9x9 on-the-go, profile 80
        fastRuns(true, 80);
    case 8:                                  // SW4: as SW1+SW3 (70), no turn centring on the end cell
        fastRuns(true, 70, false);
    case 9:                                  // SW4+SW1: as SW2+SW3 (80), no turn centring on the end cell
        fastRuns(true, 80, false);
    case 10:                                 // SW4+SW2: fast run from the line, on-the-go 70 (tuning)
        fastRuns(false, 70);
    case 11:                                 // SW4+SW1+SW2: fast run from the line, on-the-go 80 (tuning)
        fastRuns(false, 80);
    case 2: {
        Serial.println(F("LINE + 9x9 MAPPING: robot on the start special cell facing the line, hand signal."));
        waitForHandSignal();
        unsigned long start = millis();
        if (missionLine(false) != LINE_DONE_END) { Serial.println(F("=== RUN STOPPED before the 9x9 ===")); return; }
        bool ok = missionMainMaze(true, true);
        Serial.print(F("Mapping run time: ")); Serial.print((millis() - start) / 1000.0f, 1); Serial.println(F(" s"));
        if (!ok) { Serial.println(F("=== MAPPING FAILED ===")); return; }
        fastRuns(false);
    }
    case 4:
        Serial.println(F("9x9 MAPPING ONLY: robot on the end special cell facing the 9x9, hand signal."));
        if (!missionMainMaze(false, true)) return;
        fastRuns(false);
    case 7:
        mazeErase(MAZE_SLOT_MAIN);
        Serial.println(F("Saved 9x9 map erased. Set the DIP switch back and press reset."));
        return;
    default:
        Serial.println(F("DIP setting not used. See missionRunMain() in lib/Mission/Mission.h for the list, set one and press reset."));
        return;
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
        Serial.println(F("FAST RUN: saved map and shortest route:"));
        printMaze(mazeMap, Serial);
        planGoalRoute();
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
