#include "MazeNav.h"
#include "EventLog.h"
#include "Gyro.h"
#include "WhiteCell.h"
#include "Sensing.h"
#include "Turns.h"
#include "StraightMove.h"

MazeRunOptions mazeOpt;

Maze    mazeMap;
uint8_t mazeCell       = 0;
uint8_t mazeStart      = 0;
uint8_t mazeHeading    = DIR_NORTH;
Move    mazeRoute[MAZE_MAX_CELLS];
bool    mazeAbort      = false;
float   arrivalWhiteCm = -1.0f;

void faceDir(uint8_t dir) {
    uint8_t diff = (dir - mazeHeading) & 3;
    if (diff == 1)      turnBy(90.0f);
    else if (diff == 2) turnBy(180.0f);
    else if (diff == 3) turnBy(-90.0f);
    mazeHeading = dir;
}

// Robot faces away from a wall: back into it, reset the gyro, drive to the cell centre.
// The gyro is reset only if the robot really squared up on a wall.
bool squareOnBackWall() {
    float cm = 0.0f;
    if (!backIntoWall(cm)) {
        Serial.print(F("  no wall behind (backed ")); Serial.print(cm, 1);
        Serial.println(F(" cm) - gyro not reset"));
        driveStraightCm(cm);   // undo the reverse
        return false;
    }
    float drift = gyroYaw() - headingRef;   // how far off the gyro's "straight" was
    if (gyroReady()) gyroCalibrate();       // robot is still against the wall: fresh bias
    gyroResetYaw();
    headingRef = 0.0f;
    Serial.print(F("  squared on the wall: backed "));  Serial.print(cm, 1);
    Serial.print(F(" cm, gyro was off by "));         Serial.print(drift, 1);
    Serial.println(F(" deg -> reset"));
    driveStraightCm(BUMP_TO_CENTER_CM);
    return true;
}

// Map says: walls in front, left and right of the robot.
bool atDeadEnd() {
    return mazeMap.hasWall(mazeCell, mazeHeading) &&
           mazeMap.hasWall(mazeCell, dirLeft(mazeHeading)) &&
           mazeMap.hasWall(mazeCell, dirRight(mazeHeading));
}

// Squares on the wall ahead at the exact centre distance, if there is one. Prints the result.
void centreOnFrontWall(const __FlashStringHelper *name) {
    if (gyroReady()) gyroCalibrate(100);   // robot is still: refresh the gyro bias
    float f, l, r;
    senseMedian(f, l, r);
    if (f >= FRONT_WALL_CM) {
        Serial.print(F("  no ")); Serial.print(name); Serial.println(F(" wall to centre on - skipped"));
        return;
    }
    alignToFrontWall(FRONT_CENTER_CM);
    senseMedian(f, l, r);
    Serial.print(F("  centred on ")); Serial.print(name);
    Serial.print(F(" wall: F="));     Serial.println(f, 1);
}

// No-touch dead-end centring. The robot faces the dead-end wall and must end facing exitDir
// (the way back). Wall ahead -> forward position; turn right, side wall -> sideways position;
// turn right again -> facing the exit. Same 180 degrees in total as a plain U-turn.
void deadEndCentre(uint8_t exitDir) {
    if (mazeOpt.deadEnd180) {             // test: end wall only, then a single 180 turn
        Serial.println(F("  dead end: centring on the end wall, one 180 turn (no touch)"));
        elog.println(F("dead end 180"));
        centreOnFrontWall(F("end"));
        faceDir(exitDir);
        return;
    }
    Serial.println(F("  dead end: centring on the end wall and a side wall (no touch)"));
    elog.println(F("dead end"));
    centreOnFrontWall(F("end"));
    faceDir(dirRight(mazeHeading));
    centreOnFrontWall(F("side"));
    faceDir(exitDir);
}

// Start cell: outer walls behind and to the left. Turn to the back wall (forward position),
// then to the left wall (sideways position), then back to North.
void startCentre() {
    Serial.println(F("Start: centring on the back and left walls (no touch)"));
    faceDir(DIR_SOUTH);
    centreOnFrontWall(F("back"));
    faceDir(DIR_WEST);
    centreOnFrontWall(F("left"));
    faceDir(DIR_NORTH);
}

// Turns to dir. A U-turn in a dead end also centres the robot first (deadEndCentre, no touch)
// or squares up on the wall and resets the gyro (deadEndSquare, touches).
void faceDirSquaring(uint8_t dir) {
    bool uTurn = dir == dirBack(mazeHeading);
    bool dead  = uTurn && atDeadEnd();
    if (dead && mazeOpt.deadEndCentre) {
        deadEndCentre(dir);
        return;
    }
    if (dead && mazeOpt.deadEndSquare) Serial.println(F("  dead end: turn around and square up on the wall"));
    faceDir(dir);
    if (dead && mazeOpt.deadEndSquare) squareOnBackWall();
}

// Why the last move failed, on the serial monitor and in the run log
static void reportMoveStop() {
    Serial.print(F("STOP: move "));
    Serial.print(lastMoveTimedOut ? F("timed out") : F("ended off course"));
    Serial.print(F(", heading off by ")); Serial.print(lastMoveYawDev, 1);
    Serial.print(F(" deg (gyro resets ")); Serial.print(gyroResets());
    Serial.print(F(", bad reads ")); Serial.print(gyroReadErrors()); Serial.println(')');
    elog.print(F("STOP: move ")); elog.print(lastMoveTimedOut ? F("timeout") : F("off course"));
    elog.print(F(" yaw ")); elog.print((int)lastMoveYawDev);
    elog.print(F(" gr ")); elog.print(gyroResets()); elog.print('/'); elog.println(gyroReadErrors());
}

// Drives one cell ahead. Checks the front first: false = a wall is there after all and the
// robot does not move (or mazeAbort: the move went wrong). The map is corrected only while
// exploring (updateMap = true).
bool driveOneCell(bool updateMap) {
    float f, l, r;
    senseMedian(f, l, r);
    if (f < FRONT_WALL_CM) {
        if (updateMap) {
            Serial.println(F("  wall ahead after all - map corrected, not moving"));
            elog.println(F("wall ahead after all"));
            mazeMap.setWall(mazeCell, mazeHeading, true);
        } else {
            Serial.println(F("  wall ahead that is not in the map - stopping (map unchanged)"));
        }
        return false;
    }
    moveForwardPID();
    mazeCell = mazeMap.neighbour(mazeCell, mazeHeading);
    arrivalWhiteCm = driveOpt.whiteCheck ? whiteMoveCm() : -1.0f;
    if (!lastMoveOk) {
        reportMoveStop();
        mazeAbort = true;
        return false;
    }
    return true;
}

// Drives a straight of `cells` cells in ONE move (no stop at each cell centre) on the finished
// map. false = a wall in front before starting, the move went wrong, or it stopped early on a
// wall that is not in the map. mazeCell is moved by the cells actually driven.
bool driveStraightCells(uint8_t cells) {
    float f, l, r;
    senseMedian(f, l, r);
    if (f < FRONT_WALL_CM) {
        Serial.println(F("  wall ahead that is not in the map - stopping (map unchanged)"));
        return false;
    }
    moveForwardCells(cells);
    uint8_t done = (uint8_t)(((lastMoveL + lastMoveR) / 2.0f) / TICKS_PER_CELL_25CM + 0.5f);
    if (done > cells) done = cells;
    for (uint8_t c = 0; c < done; c++) mazeCell = mazeMap.neighbour(mazeCell, mazeHeading);
    if (!lastMoveOk) {
        reportMoveStop();
        mazeAbort = true;
        return false;
    }
    if (done < cells) {
        Serial.print(F("  stopped after ")); Serial.print(done); Serial.print(F(" of "));
        Serial.print(cells); Serial.println(F(" cells: wall that is not in the map"));
        return false;
    }
    return true;
}

// Drives a planned route on the finished map. The map is not changed.
// Each straight is one continuous move with the speed row in use. Before every turn it squares
// up on a front wall and refreshes the gyro bias, as exploring does.
// Prints the time of each part: the numbers for ROUTE_*_TIME in config.h.
bool driveRoute(const Move moves[], int count) {
    for (int i = 0; i < count; i++) {
        unsigned long t0 = millis();
        if (gyroReady()) gyroCalibrate(100);
        float f, l, r;
        senseMedian(f, l, r);
        if (f < FRONT_WALL_CM) alignToFrontWall();
        faceDirSquaring((mazeHeading + moves[i].turn + 4) & 3);
        unsigned long t1 = millis();
        bool ok = moves[i].cells == 0 || driveStraightCells(moves[i].cells);
        Serial.print(F("  move ")); Serial.print(i + 1);
        Serial.print(F(": turn ")); Serial.print(moves[i].turn);
        Serial.print(F(" prep+turn ")); Serial.print(t1 - t0);
        Serial.print(F(" ms, ")); Serial.print(moves[i].cells);
        Serial.print(F(" cells ")); Serial.print(millis() - t1); Serial.println(F(" ms"));
        if (!ok) return false;
    }
    float f, l, r;
    senseMedian(f, l, r);
    if (f < FRONT_WALL_CM) alignToFrontWall();
    return true;
}

// Start of a run: robot in the bottom-left cell facing North. Gyro zeroed, centred in the cell.
void startOfRun() {
    mazeCell    = mazeStart;
    mazeHeading = DIR_NORTH;
    mazeAbort   = false;
    if (gyroReady()) gyroCalibrate();
    gyroResetYaw();
    headingRef = 0.0f;
    if (mazeOpt.deadEndCentre) {          // no touch: centre on the outer walls behind and to the left
        startCentre();
    } else if (mazeOpt.deadEndSquare) {   // the start cell always has the outer wall behind the robot
        Serial.println(F("Start: square up on the wall behind"));
        squareOnBackWall();
    }
}
