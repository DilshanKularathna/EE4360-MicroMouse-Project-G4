#include "Explore.h"
#include "EventLog.h"
#include <string.h>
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
#include "StatusLed.h"

uint8_t whiteCell  = MAZE_NO_CELL;
uint8_t markerCell = MAZE_NO_CELL;
static uint8_t cellWhiteCm[MAZE_MAX_CELLS];   // white seen driving into each cell (cm, method B)
static unsigned long exploreStartMs = 0;   // TEMP (testing): mapping start, for the time to the goal

// Checks the floor of the cell the robot stands on (IR array) and, if it is white, makes it
// the goal. Uses the reading on the cell centre and the white seen while driving in.
void checkWhiteCell() {
    if (!driveOpt.whiteCheck) return;
    if (mazeOpt.startNotGoal && mazeCell == mazeStart) {   // end special cell: white strip under the array
        arrivalWhiteCm = -1.0f;
        Serial.println(F("  floor: start cell (end special cell) - not checked"));
        return;
    }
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
        ledSignal();                       // white goal cell found
        mazeMap.setGoal(mazeCell);
        Serial.print(F("*** WHITE CELL found at (")); Serial.print(mazeMap.xOf(mazeCell));
        Serial.print(',');                          Serial.print(mazeMap.yOf(mazeCell));
        Serial.print(F(") cell "));                 Serial.print(mazeCell);
        Serial.println(F(" -> goal ***"));
        elog.print(F("*** WHITE CELL at ")); elog.print(mazeMap.xOf(mazeCell)); elog.print(',');
        elog.println(mazeMap.yOf(mazeCell));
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
    // run log: cell and facing; the distances only when one is odd (6-20 cm: not a wall next to
    // the robot, not clearly open = robot off the cell centre?). The walls are in the map at the end.
    elog.print('c'); elog.print(mazeMap.xOf(mazeCell)); elog.print(',');
    elog.print(mazeMap.yOf(mazeCell)); elog.print("NESW"[mazeHeading]);
    if ((f > 6 && f < 20) || (l > 6 && l < 20) || (r > 6 && r < 20)) {
        elog.print(F(" odd F")); elog.print((int)f); elog.print(F(" L")); elog.print((int)l);
        elog.print(F(" R")); elog.print((int)r);
    }
    if (driveOpt.lineMarker) {   // white floor under the IR array on the way here (black maze: ~0)
        float w = markerWhiteCm();
        uint8_t wc = (uint8_t)min(w + 0.5f, 255.0f);
        if (wc > cellWhiteCm[mazeCell]) cellWhiteCm[mazeCell] = wc;
        if (w >= 1.0f) {
            elog.print(F(" w")); elog.print((int)(w + 0.5f));
            Serial.print(F("  white floor under the IR array on the way in: ")); Serial.print(w, 1);
            Serial.println(F(" cm"));
        }
    }
    elog.println();
    checkWhiteCell();
    mazeMap.setVisited(mazeCell);
}

int planGoalRoute() {
    int n = planRoute(mazeMap, mazeStart, DIR_NORTH, mazeMap.goal(), mazeOpt.routeCost, mazeRoute, MAZE_MAX_CELLS);
    Serial.print(F("Route start -> G: ")); printRoute(mazeRoute, n, Serial);
    if (n >= 0) {
        uint16_t t = routeTime(mazeMap, mazeStart, DIR_NORTH, mazeMap.goal(), true, mazeOpt.routeCost);
        Serial.print(F("Estimated time (ROUTE_* in config.h): "));
        Serial.print(t / 100.0f, 1); Serial.println(F(" s"));
    }
    return n;
}

void printGoalRoute() {
    planGoalRoute();
    Serial.println(fastestRouteProven(mazeMap, mazeStart, DIR_NORTH, mazeOpt.routeCost)
                       ? F("Fastest route proven")
                       : F("Fastest route NOT proven (unexplored cells may hold a faster one)"));
}

// Special cell seen in the last move: the full pattern (the move stopped on it), or a pattern
// that was still going when the move ended at the cell centre (runLineMode(true) finishes it).
static bool markerSeen() {
    if (!mazeOpt.stopAtMarker || !driveOpt.lineMarker || !driveOpt.markerStop) return false;
    return lineModePending || markerState() == MARKER_STARTED;
}

// Mapping run: explore until the white cell is found (and, with mazeOpt.proveShortest, until no
// unexplored cell can hold a faster route to it), then drive to the white cell, stop there
// and save the map to EEPROM. Returns true when a map with a goal was saved.
// Before the goal is known every unvisited cell is a target; after that only the cells a
// faster route could still pass through (usefulUnvisited).
// ---- Special cell from the map (method A) + white floor (method B) ----
// A: the line leaves the small maze through its only opening, so the cell with a known-open side
//    to the outside of the maze is the special cell. Needs startMiddle (the maze edges are found
//    from the visited cells), works without the IR array.
// B: the maze floor is black, only the special cell has white: cellWhiteCm[] = white seen under
//    the IR array while driving into each cell. Logged as a check on the A choice.
bool    mazeExitStart = false;              // mapping ended on the exit cell, facing the exit
uint8_t mazeExitDir   = DIR_NORTH;          // ...the side of that cell the line leaves through

static bool insideRealMaze(uint8_t cell);

// A visited cell with a side known to be open and leading out of the maze. false = none yet.
static bool findExit(uint8_t &cell, uint8_t &dir) {
    if (!mazeOpt.startMiddle || !mazeOpt.stopAtMarker) return false;
    for (uint8_t c = 0; c < mazeMap.cellCount(); c++) {
        if (!mazeMap.isVisited(c)) continue;
        for (uint8_t d = 0; d < 4; d++) {
            if (!mazeMap.isKnown(c, d) || mazeMap.hasWall(c, d)) continue;
            if (insideRealMaze(mazeMap.neighbour(c, d))) continue;
            cell = c;
            dir  = d;
            return true;
        }
    }
    return false;
}

// startMiddle: the real maze is mazeOpt.realSize cells a side ((grid + 1) / 2 when it is 0) around
// the start. Once the visited cells span that many in x (or y), a cell beyond that is outside the
// maze (e.g. its exit). A side that leaves the GRID is always stored as a wall (Maze::setWall), so
// the grid must be big enough to hold the exit's outside neighbour: the start in the middle of a
// grid of 2 * realSize + 1 cells leaves realSize cells on every side.
static bool insideRealMaze(uint8_t cell) {
    if (!mazeOpt.startMiddle) return true;
    if (cell == MAZE_NO_CELL) return false;
    int n = mazeOpt.realSize ? mazeOpt.realSize : (mazeMap.size() + 1) / 2;
    int minX = 99, maxX = -1, minY = 99, maxY = -1;
    for (uint8_t c = 0; c < mazeMap.cellCount(); c++) {
        if (!mazeMap.isVisited(c)) continue;
        int x = mazeMap.xOf(c), y = mazeMap.yOf(c);
        if (x < minX) minX = x;
        if (x > maxX) maxX = x;
        if (y < minY) minY = y;
        if (y > maxY) maxY = y;
    }
    int x = mazeMap.xOf(cell), y = mazeMap.yOf(cell);
    return x >= maxX - (n - 1) && x <= minX + (n - 1) && y >= maxY - (n - 1) && y <= minY + (n - 1);
}

// fastBacktrack: walks the explore choices (nextExploreDir) on the map without moving, while
// they lead through visited cells, and writes them as route moves into mazeRoute. The route
// ends on the last visited cell before an unvisited one, so new cells are still entered and
// sensed one at a time as before. Returns the number of moves (0 = nothing to drive).
static int knownPathMoves(const uint8_t *targets) {
    uint8_t c = mazeCell, h = mazeHeading;
    int     n = 0;
    for (uint8_t step = 0; step < MAZE_MAX_CELLS; step++) {
        uint8_t d;
        if (!nextExploreDir(mazeMap, c, h, d, targets)) break;
        uint8_t next = mazeMap.neighbour(c, d);
        if (next == MAZE_NO_CELL || !mazeMap.isVisited(next)) break;
        if (n > 0 && d == h) {
            mazeRoute[n - 1].cells++;            // same direction: longer straight
        } else {
            uint8_t t = (uint8_t)(d - h) & 3;
            mazeRoute[n].turn  = (t == 3) ? -1 : (int8_t)t;
            mazeRoute[n].cells = 1;
            n++;
        }
        c = next;
        h = d;
    }
    return n;
}

bool exploreMaze() {
    mazeMap.reset(mazeOpt.size);
    mazeStart = mazeOpt.startMiddle ? mazeMap.cellAt(mazeOpt.size / 2, mazeOpt.size / 2) : 0;
    if (mazeOpt.stopAtMarker)       mazeMap.setGoal(MAZE_NO_CELL);        // the special cell sets it
    else if (!driveOpt.whiteCheck)  mazeMap.setGoal(mazeOpt.fixedGoal);   // otherwise the white cell sets it
    whiteCell       = MAZE_NO_CELL;
    markerCell      = MAZE_NO_CELL;
    mazeExitStart   = false;
    memset(cellWhiteCm, 0, sizeof(cellWhiteCm));
    markerWhiteCm();                          // start the white count from here
    arrivalWhiteCm  = -1.0f;
    lineModePending = false;
    if (driveOpt.lineMarker) markerReset();

    Serial.print(F("MAZE MAPPING ")); Serial.print(mazeOpt.size); Serial.print('x'); Serial.println(mazeOpt.size);
    if (mazeOpt.fromLine) {
        // Already centred on the start cell by missionCentreEndCell(), yaw 0 = North: keep the
        // gyro as it is (a reset would drop the turn error that is still measured in the yaw).
        Serial.println(F("Starting from the end special cell (9x9 start), facing North."));
        mazeCell    = mazeStart;
        mazeHeading = DIR_NORTH;
        mazeAbort   = false;
        headingRef  = 0.0f;
    } else {
        if (mazeOpt.startMiddle) {
            Serial.print(F("Start = middle cell (")); Serial.print(mazeOpt.size / 2); Serial.print(',');
            Serial.print(mazeOpt.size / 2);
            Serial.println(F(") of the grid: the maze may lie in any direction, any facing."));
        } else {
            Serial.println(F("Place the robot in the bottom-left cell, maze ahead and to the right."));
        }
        waitForHandSignal();
        startOfRun();
    }

    unsigned long start = millis();
    exploreStartMs      = start;   // TEMP (testing)
    uint16_t      moves = 0;
    bool          ok    = true;
    bool skipSense = false;
    while (true) {
        if (!skipSense) senseCell();
        skipSense = false;

        // Method A: the maze exit is known -> that cell is the special cell (line start)
        uint8_t exitCell, exitDir;
        if (findExit(exitCell, exitDir)) {
            Serial.print(F("*** MAZE EXIT at (")); Serial.print(mazeMap.xOf(exitCell)); Serial.print(',');
            Serial.print(mazeMap.yOf(exitCell)); Serial.print(F(") side ")); Serial.print("NESW"[exitDir]);
            Serial.print(F(" -> special cell (white seen there: ")); Serial.print(cellWhiteCm[exitCell]);
            Serial.println(F(" cm) ***"));
            if (mazeCell != exitCell) {
                int n = planRoute(mazeMap, mazeCell, mazeHeading, exitCell, mazeOpt.routeCost,
                                  mazeRoute, MAZE_MAX_CELLS);
                Serial.print(F("Driving to the exit cell: ")); printRoute(mazeRoute, n, Serial);
                if (n < 0 || !driveRoute(mazeRoute, n)) {
                    if (mazeAbort || n < 0 || ++moves >= 400) { ok = false; break; }
                    continue;                   // a wall that was not in the map: sense and re-plan
                }
            }
            faceDir(exitDir);
            float f, l, r;
            senseMedian(f, l, r);
            if (f < FRONT_WALL_CM) {            // the opening was a bad reading: map it and go on
                Serial.println(F("  exit side is a wall after all - mapping goes on"));
                elog.println(F("exit was a wall after all"));
                mazeMap.setWall(mazeCell, exitDir, true);
                continue;
            }
            markerCell    = mazeCell;
            ledSignal();                    // 4x4 exit special cell (4x4 -> line)
            mazeMap.setGoal(mazeCell);
            mazeExitStart = true;
            mazeExitDir   = exitDir;
            elog.print(F("*** SPECIAL CELL (maze exit) at ")); elog.print(mazeMap.xOf(mazeCell));
            elog.print(','); elog.print(mazeMap.yOf(mazeCell)); elog.print(F(" side "));
            elog.print("NESW"[exitDir]); elog.print(F(", white seen ")); elog.print(cellWhiteCm[mazeCell]);
            elog.println(F(" cm"));
            if (cellWhiteCm[mazeCell] < SPECIAL_WHITE_MIN_CM)
                Serial.println(F("  (check B: little white seen in this cell - IR floor reading?)"));
            break;
        }

        uint8_t        useful[MAZE_MASK_BYTES];
        const uint8_t *targets = nullptr;                                  // nullptr = every unvisited cell
        if (mazeOpt.startMiddle && mazeMap.goal() == MAZE_NO_CELL) {
            // only the unvisited cells that can still be inside the real maze
            memset(useful, 0, sizeof(useful));
            uint8_t left = 0;
            for (uint8_t c = 0; c < mazeMap.cellCount(); c++)
                if (!mazeMap.isVisited(c) && insideRealMaze(c)) { useful[c / 8] |= 1 << (c % 8); left++; }
            if (left == 0) break;                                          // whole maze visited
            targets = useful;
        }
        if (mazeMap.goal() != MAZE_NO_CELL && !mazeOpt.exploreAll) {
            if (!mazeOpt.proveShortest) break;                             // goal found: enough
            uint8_t left = mazeOpt.proveByRoute
                ? routeCandidateCells(mazeMap, mazeStart, DIR_NORTH, mazeOpt.routeCost, useful)
                : usefulUnvisited(mazeMap, mazeStart, DIR_NORTH, mazeOpt.routeCost, useful);
            if (left == 0) break;                                          // fastest route proven
            Serial.print(F("  cells that could still give a faster route: ")); Serial.println(left);
            targets = useful;
        }
        uint8_t dir;
        if (!nextExploreDir(mazeMap, mazeCell, mazeHeading, dir, targets)) break;   // nothing left to visit
        if (!insideRealMaze(mazeMap.neighbour(mazeCell, dir))) {
            // An opening out of the maze (its exit): never drive out, treat it as a wall
            Serial.print(F("  ")); Serial.print("NESW"[dir]);
            Serial.println(F(" side leads out of the maze - treated as a wall"));
            elog.print(F("exit side ")); elog.print("NESW"[dir]); elog.println(F(" blocked"));
            mazeMap.setWall(mazeCell, dir, true);
            skipSense = true;                // re-plan without sensing (it would reopen the side)
            continue;
        }
        // Next step is into a visited cell: drive the whole known stretch as one route, without
        // stopping to sense in each cell. Not while the IR array must stop a move on the special
        // cell (markerStop): there every move is watched. Same speed as the mapping moves.
        if (mazeOpt.fastBacktrack && !(driveOpt.lineMarker && driveOpt.markerStop) &&
            mazeMap.isVisited(mazeMap.neighbour(mazeCell, dir))) {
            int n = knownPathMoves(targets);
            if (n > 0) {
                Serial.print(F("  through visited cells: ")); printRoute(mazeRoute, n, Serial);
                elog.print(F("backtrack ")); elog.print(n); elog.println(F(" moves"));
                bool done = driveRoute(mazeRoute, n);
                if (driveOpt.lineMarker) markerWhiteCm();   // white on the way: visited cells, drop it
                if (mazeAbort) { ok = false; break; }
                if (++moves >= 400) {
                    Serial.println(F("STOP: too many moves (sensor or drive problem?)"));
                    elog.println(F("STOP: too many moves"));
                    ok = false;
                    break;
                }
                skipSense = done;            // arrived on a visited cell: nothing new to sense
                continue;                    // stopped early (wall not in the map): sense, re-plan
            }
        }
        faceDirSquaring(dir);
        if (!driveOneCell(true)) {
            if (mazeAbort) { ok = false; break; }
            continue;                        // wall found after the turn: sense again and re-plan
        }
        if (markerSeen()) {           // special cell: mapping ends here, line mode next
            markerCell = mazeCell;
            ledSignal();                    // special cell seen by the IR array (4x4 -> line)
            mazeMap.setGoal(mazeCell);
            Serial.print(F("*** SPECIAL CELL (line start) at (")); Serial.print(mazeMap.xOf(mazeCell));
            Serial.print(',');                                    Serial.print(mazeMap.yOf(mazeCell));
            Serial.print(F(") cell "));                           Serial.print(mazeCell);
            Serial.print(F(", marker "));                         Serial.print(markerStepName());
            Serial.println(F(" ***"));
            elog.print(F("*** SPECIAL CELL at ")); elog.print(mazeMap.xOf(mazeCell)); elog.print(',');
            elog.print(mazeMap.yOf(mazeCell)); elog.print(F(" (")); elog.print(markerStepName());
            elog.println(')');
            break;
        }
        if (++moves >= 400) {
            Serial.println(F("STOP: too many moves (sensor or drive problem?)"));
            elog.println(F("STOP: too many moves"));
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
    elog.print(ok ? F("MAPPING DONE") : F("MAPPING STOPPED")); elog.print(F(" moves="));
    elog.print(moves); elog.print(F(" visited=")); elog.print(mazeMap.visitedCount());
    elog.print(F(" t=")); elog.print((millis() - start) / 1000); elog.print(F("s stack free "));
    elog.println(elogStackFree());
    // Compact map: one hex digit per cell = its walls (1 N, 2 E, 4 S, 8 W), '.' = not visited,
    // top row first. S = start, G = goal.
    elog.print(F("map ")); elog.print(mazeMap.size()); elog.print('x'); elog.print(mazeMap.size());
    elog.print(F(" S")); elog.print(mazeMap.xOf(mazeStart)); elog.print(','); elog.print(mazeMap.yOf(mazeStart));
    if (mazeMap.goal() != MAZE_NO_CELL) {
        elog.print(F(" G")); elog.print(mazeMap.xOf(mazeMap.goal())); elog.print(',');
        elog.print(mazeMap.yOf(mazeMap.goal()));
    }
    elog.println();
    for (int8_t y = mazeMap.size() - 1; y >= 0; y--) {
        for (uint8_t x = 0; x < mazeMap.size(); x++) {
            uint8_t c = mazeMap.cellAt(x, y);
            if (!mazeMap.isVisited(c)) { elog.print('.'); continue; }
            uint8_t w = 0;
            for (uint8_t d = 0; d < 4; d++) if (mazeMap.hasWall(c, d)) w |= 1 << d;
            elog.print("0123456789abcdef"[w]);
        }
        elog.println();
    }
    if (mazeMap.goal() == MAZE_NO_CELL) {
        Serial.println(mazeOpt.stopAtMarker ? F("Special cell: NOT FOUND - map not saved")
                                            : F("White cell: NOT FOUND - map not saved"));
        elog.println(mazeOpt.stopAtMarker ? F("special cell NOT FOUND") : F("white cell NOT FOUND"));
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
    // (unless driveToGoal is off: the map is saved where the robot stopped)
    if (mazeOpt.driveToGoal && mazeCell != mazeMap.goal()) {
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
    Serial.println(mazeCell == mazeMap.goal() ? F("Stopped on the goal cell.") : F("Mapping done - stopped here (no drive to the goal)."));

    bool saved = mazeSave(mazeMap, mazeOpt.storeSlot);
    Serial.println(saved ? F("Map saved to EEPROM.") : F("EEPROM save FAILED (read-back mismatch)"));
    return saved;
}
