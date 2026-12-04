#include "Explore.h"
#include "config.h"
#include "Gyro.h"
#include "MotorDriver.h"
#include "WhiteCell.h"
#include "LineFollower.h"
#include "MazePrint.h"
#include "MazeStore.h"
#include "Sensing.h"
#include "Turns.h"
#include "StraightMove.h"
#include "HeadingFix.h"
#include "MazeNav.h"

uint8_t whiteCell  = MAZE_NO_CELL;
uint8_t markerCell = MAZE_NO_CELL;
static unsigned long exploreStartMs = 0;   // TEMP (testing): mapping start, for the time to the goal

// Checks the floor of the cell the robot stands on (IR array) and, if it is white, makes it
// the goal. Uses the reading on the cell centre and the white seen while driving in.
void checkWhiteCell() {
    if (!driveOpt.whiteCheck) return;
    bool  here   = whiteCellHere();
    float moveCm = arrivalWhiteCm;
    arrivalWhiteCm = -1.0f;   // used once: a later sense in this cell (after a turn) has no move
    bool  white  = here || moveCm >= WHITE_CELL_MOVE_CM;

    Serial.print(F("  floor: centre white reads ")); Serial.print(whiteLastReads());
    Serial.print('/');                              Serial.print(WHITE_CELL_READS);
    Serial.print(F(" (")); Serial.print(whiteLastCount()); Serial.print(F("/8 sensors)"));
    if (moveCm >= 0.0f) { Serial.print(F(", on the way in ")); Serial.print(moveCm, 1); Serial.print(F(" cm")); }
    Serial.println(white ? F("  -> WHITE") : F(""));
    if (!white) return;

    if (whiteCell == MAZE_NO_CELL) {
        whiteCell = mazeCell;
        mazeMap.setGoal(mazeCell);
        Serial.print(F("*** WHITE CELL found at (")); Serial.print(mazeMap.xOf(mazeCell));
        Serial.print(',');                          Serial.print(mazeMap.yOf(mazeCell));
        Serial.print(F(") cell "));                 Serial.print(mazeCell);
        Serial.println(F(" -> goal ***"));
        // TEMP (testing): time from the start of mapping to finding the goal
        Serial.print(F("*** TIME TO GOAL: ")); Serial.print((millis() - exploreStartMs) / 1000.0f, 1);
        Serial.println(F(" s ***"));
    } else if (whiteCell != mazeCell) {
        Serial.print(F("  warning: white again at cell ")); Serial.print(mazeCell);
        Serial.print(F(", goal stays cell "));              Serial.println(whiteCell);
    }
}

// Records one side reading. An unsure side reading does not overwrite a side that is
// already known (e.g. a clear front reading taken in the neighbouring cell).
static void recordSide(uint8_t dir, float d, bool isSide) {
    bool wall   = d < (isSide ? WALL_THRESHOLD : FRONT_WALL_CM);
    bool unsure = isSide && !wall && d < SIDE_UNSURE_CM;
    if (unsure && mazeMap.isKnown(mazeCell, dir)) {
        Serial.print(mazeMap.hasWall(mazeCell, dir) ? F(" wall(kept)") : F(" open(kept)"));
        return;
    }
    mazeMap.setWall(mazeCell, dir, wall);
    Serial.print(wall ? F(" wall") : (unsure ? F(" open?") : F(" open")));
}

// Robot is stopped on a cell centre: record front, left and right, mark the cell visited.
void senseCell() {
    if (gyroReady()) gyroCalibrate(100);   // robot is still: refresh the gyro bias
    float f, l, r;
    senseMedian(f, l, r);
    if (f < FRONT_WALL_CM) {               // wall ahead: square up on it, then read again
        alignToFrontWall();
        senseMedian(f, l, r);
    }
    Serial.print(F("cell (")); Serial.print(mazeMap.xOf(mazeCell));
    Serial.print(',');        Serial.print(mazeMap.yOf(mazeCell));
    Serial.print(F(") facing ")); Serial.print("NESW"[mazeHeading]);
    Serial.print(F("  F="));   Serial.print(f, 1); recordSide(mazeHeading, f, false);
    Serial.print(F("  L="));   Serial.print(l, 1); recordSide(dirLeft(mazeHeading), l, true);
    Serial.print(F("  R="));   Serial.print(r, 1); recordSide(dirRight(mazeHeading), r, true);
    Serial.println();
    checkWhiteCell();
    mazeMap.setVisited(mazeCell);
}

int planGoalRoute() {
    int n = planRoute(mazeMap, 0, DIR_NORTH, mazeMap.goal(), mazeOpt.routeCost, mazeRoute, MAZE_MAX_CELLS);
    Serial.print(F("Route start -> G: ")); printRoute(mazeRoute, n, Serial);
    if (n >= 0) {
        uint16_t t = routeTime(mazeMap, 0, DIR_NORTH, mazeMap.goal(), true, mazeOpt.routeCost);
        Serial.print(F("Estimated time (ROUTE_* in config.h): "));
        Serial.print(t / 100.0f, 1); Serial.println(F(" s"));
    }
    return n;
}

void printGoalRoute() {
    planGoalRoute();
    Serial.println(fastestRouteProven(mazeMap, 0, DIR_NORTH, mazeOpt.routeCost)
                       ? F("Fastest route proven")
                       : F("Fastest route NOT proven (unexplored cells may hold a faster one)"));
}

// Special cell seen in the last move: the full pattern (the move stopped on it), or a pattern
// that was still going when the move ended at the cell centre (runLineMode(true) finishes it).
static bool markerSeen() {
    if (!mazeOpt.stopAtMarker || !driveOpt.lineMarker) return false;
    return lineModePending || markerState() == MARKER_STARTED;
}

// Mapping run: explore until the white cell is found (and, with mazeOpt.proveShortest, until no
// unexplored cell can hold a faster route to it), then drive to the white cell, stop there
// and save the map to EEPROM. Returns true when a map with a goal was saved.
// Before the goal is known every unvisited cell is a target; after that only the cells a
// faster route could still pass through (usefulUnvisited).
bool exploreMaze() {
    mazeMap.reset(mazeOpt.size);
    if (mazeOpt.stopAtMarker)       mazeMap.setGoal(MAZE_NO_CELL);        // the special cell sets it
    else if (!driveOpt.whiteCheck)  mazeMap.setGoal(mazeOpt.fixedGoal);   // otherwise the white cell sets it
    whiteCell       = MAZE_NO_CELL;
    markerCell      = MAZE_NO_CELL;
    arrivalWhiteCm  = -1.0f;
    lineModePending = false;
    if (driveOpt.lineMarker) markerReset();

    Serial.print(F("MAZE MAPPING ")); Serial.print(mazeOpt.size); Serial.print('x'); Serial.println(mazeOpt.size);
    Serial.println(F("Place the robot in the bottom-left cell, maze ahead and to the right."));
    waitForHandSignal();
    startOfRun();

    unsigned long start = millis();
    exploreStartMs      = start;   // TEMP (testing)
    uint16_t      moves = 0;
    bool          ok    = true;
    while (true) {
        senseCell();
        uint8_t        useful[MAZE_MASK_BYTES];
        const uint8_t *targets = nullptr;                                  // nullptr = every unvisited cell
        if (mazeMap.goal() != MAZE_NO_CELL) {
            if (!mazeOpt.proveShortest) break;                             // goal found: enough
            uint8_t left = usefulUnvisited(mazeMap, 0, DIR_NORTH, mazeOpt.routeCost, useful);
            if (left == 0) break;                                          // fastest route proven
            Serial.print(F("  cells that could still give a faster route: ")); Serial.println(left);
            targets = useful;
        }
        uint8_t dir;
        if (!nextExploreDir(mazeMap, mazeCell, mazeHeading, dir, targets)) break;   // nothing left to visit
        faceDirSquaring(dir);
        if (!driveOneCell(true)) {
            if (mazeAbort) { ok = false; break; }
            continue;                        // wall found after the turn: sense again and re-plan
        }
        if (markerSeen()) {                  // special cell: mapping ends here, line mode next
            markerCell = mazeCell;
            mazeMap.setGoal(mazeCell);
            Serial.print(F("*** SPECIAL CELL (line start) at (")); Serial.print(mazeMap.xOf(mazeCell));
            Serial.print(',');                                    Serial.print(mazeMap.yOf(mazeCell));
            Serial.print(F(") cell "));                           Serial.print(mazeCell);
            Serial.print(F(", marker "));                         Serial.print(markerStepName());
            Serial.println(F(" ***"));
            break;
        }
        if (++moves >= 400) {
            Serial.println(F("STOP: too many moves (sensor or drive problem?)"));
            ok = false;
            break;
        }
    }
    stopMotors();

    Serial.println();
    Serial.println(ok ? F("=== MAPPING DONE ===") : F("=== MAPPING STOPPED ==="));
    Serial.print(F("moves="));    Serial.print(moves);
    Serial.print(F(" visited=")); Serial.print(mazeMap.visitedCount());
    Serial.print('/');            Serial.print(mazeMap.cellCount());
    Serial.print(F(" time="));    Serial.print((millis() - start) / 1000); Serial.print(F(" s"));
    Serial.print(F(" heading fix total=")); Serial.print(headingFixTotal, 1); Serial.println(F(" deg"));
    if (mazeMap.goal() == MAZE_NO_CELL) {
        Serial.println(mazeOpt.stopAtMarker ? F("Special cell: NOT FOUND - map not saved")
                                            : F("White cell: NOT FOUND - map not saved"));
        printMaze(mazeMap, Serial);
        return false;
    }
    if (mazeOpt.stopAtMarker) {
        // Stopped on the marker, facing the line: stay here (no driving back, no route proof).
        // The marker cell's walls were not sensed (the robot is not on its centre).
        Serial.print(F("Goal G (special cell): (")); Serial.print(mazeMap.xOf(markerCell));
        Serial.print(',');                          Serial.print(mazeMap.yOf(markerCell));
        Serial.print(F(") cell "));                 Serial.println(markerCell);
        Serial.println(F("Map (North up, start = bottom-left, G = special cell, x = not visited):"));
        printMaze(mazeMap, Serial);
        planGoalRoute();
        bool saved = mazeSave(mazeMap, mazeOpt.storeSlot);
        Serial.print(saved ? F("Map saved to EEPROM slot ") : F("EEPROM save FAILED (read-back mismatch), slot "));
        Serial.println(mazeOpt.storeSlot);
        return saved;
    }
    Serial.print(F("Goal G (white cell): (")); Serial.print(mazeMap.xOf(mazeMap.goal()));
    Serial.print(',');                        Serial.print(mazeMap.yOf(mazeMap.goal()));
    Serial.print(F(") cell "));               Serial.println(mazeMap.goal());
    Serial.println(F("Map (North up, start = bottom-left, G = goal, x = not visited):"));
    printMaze(mazeMap, Serial);
    printGoalRoute();
    if (!ok) return false;

    // Exploring may have gone past the white cell to finish the proof: go back to it
    if (mazeCell != mazeMap.goal()) {
        int n = planRoute(mazeMap, mazeCell, mazeHeading, mazeMap.goal(), mazeOpt.routeCost,
                          mazeRoute, MAZE_MAX_CELLS);
        Serial.print(F("Driving to the goal: ")); printRoute(mazeRoute, n, Serial);
        if (n < 0 || !driveRoute(mazeRoute, n)) {
            stopMotors();
            Serial.println(F("Could not reach the goal - map not saved"));
            return false;
        }
    }
    stopMotors();
    Serial.println(F("Stopped on the goal cell."));

    bool saved = mazeSave(mazeMap, mazeOpt.storeSlot);
    Serial.println(saved ? F("Map saved to EEPROM.") : F("EEPROM save FAILED (read-back mismatch)"));
    return saved;
}
