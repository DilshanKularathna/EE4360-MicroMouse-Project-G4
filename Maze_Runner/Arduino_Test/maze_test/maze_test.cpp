// Self-test of the maze library on the Mega. Motors and sensors are not used.
//   pio run -e maze_test -t upload
// Open the serial monitor (115200). The last line must say ALL TESTS PASSED.
//
// A random "real" maze is generated, a simulated robot explores it with the library,
// and the result is compared with the real maze. Routes are checked against a separate
// reference solver (repeated relaxation on the real maze) for two time models.

#include <Arduino.h>
#include "Maze.h"
#include "MazeSolve.h"
#include "MazePrint.h"

#define SEEDS_PER_SIZE 25

static unsigned int checks   = 0;
static unsigned int failures = 0;
static uint32_t     seed     = 1;

static Maze truth;                       // the "real" maze
static Maze robotMap;                    // what the robot has learned
static Move route[MAZE_MAX_CELLS];

static const RouteCost FEWEST_TURNS = {100, 1, 2};     // shortest first, then fewest turns
static const RouteCost ROBOT_COST   = {80, 300, 400};  // like ROUTE_* in config.h: turns are slow

static unsigned long fullVisits     = 0;   // cells visited by full / targeted exploration
static unsigned long targetedVisits = 0;

static bool check(bool ok, const __FlashStringHelper *what) {
    checks++;
    if (!ok) {
        failures++;
        Serial.print(F("  FAIL: "));
        Serial.println(what);
    }
    return ok;
}

static uint8_t randomBelow(uint8_t n) {
    seed = seed * 1103515245UL + 12345UL;
    return (uint8_t)((seed >> 16) % n);
}

// Every cell is reachable; the extra openings create loops (several routes).
static void buildTruth(uint8_t size, uint8_t extraOpenings) {
    truth.reset(size);
    for (uint8_t cell = 0; cell < truth.cellCount(); cell++)
        for (uint8_t dir = 0; dir < 4; dir++) truth.setWall(cell, dir, true);

    uint8_t stack[MAZE_MAX_CELLS];
    bool    seen[MAZE_MAX_CELLS] = {false};
    uint8_t top = 0;
    stack[top++] = 0;
    seen[0]      = true;

    while (top > 0) {
        uint8_t cell = stack[top - 1];
        uint8_t options[4];
        uint8_t n = 0;
        for (uint8_t dir = 0; dir < 4; dir++) {
            uint8_t next = truth.neighbour(cell, dir);
            if (next != MAZE_NO_CELL && !seen[next]) options[n++] = dir;
        }
        if (n == 0) {
            top--;
            continue;
        }
        uint8_t dir  = options[randomBelow(n)];
        uint8_t next = truth.neighbour(cell, dir);
        truth.setWall(cell, dir, false);
        seen[next]   = true;
        stack[top++] = next;
    }
    for (uint8_t i = 0; i < extraOpenings; i++) {
        uint8_t cell = randomBelow(truth.cellCount());
        truth.setWall(cell, randomBelow(4), false);   // outer walls stay
    }
}

// What the robot's sensors would report: front, left, right (and back at the start).
static void sense(uint8_t cell, uint8_t heading, bool alsoBack) {
    const uint8_t dirs[4] = {heading, dirLeft(heading), dirRight(heading), dirBack(heading)};
    for (uint8_t i = 0; i < (alsoBack ? 4 : 3); i++)
        robotMap.setWall(cell, dirs[i], truth.hasWall(cell, dirs[i]));
}

static uint16_t stepCost(const RouteCost &c, uint8_t heading, uint8_t dir) {
    uint8_t turn = (dir - heading) & 3;
    return c.cell + (turn == 0 ? 0 : turn == 2 ? c.turn180 : c.turn90);
}

// Time of the fastest route in the real maze from cell 0 facing North, calculated
// differently from the library (repeated relaxation instead of Dijkstra).
static uint32_t realBestTime(uint8_t goal, const RouteCost &c) {
    static uint32_t t[MAZE_MAX_CELLS][4];
    const uint32_t  NONE = 0xFFFFFFFFUL;
    for (uint8_t cell = 0; cell < MAZE_MAX_CELLS; cell++)
        for (uint8_t h = 0; h < 4; h++) t[cell][h] = NONE;
    t[0][DIR_NORTH] = 0;

    bool changed = true;
    while (changed) {
        changed = false;
        for (uint8_t cell = 0; cell < truth.cellCount(); cell++)
            for (uint8_t h = 0; h < 4; h++) {
                if (t[cell][h] == NONE) continue;
                for (uint8_t dir = 0; dir < 4; dir++) {
                    if (truth.hasWall(cell, dir)) continue;
                    uint8_t  next = truth.neighbour(cell, dir);
                    uint32_t time = t[cell][h] + stepCost(c, h, dir);
                    if (time < t[next][dir]) {
                        t[next][dir] = time;
                        changed      = true;
                    }
                }
            }
    }
    uint32_t best = NONE;
    for (uint8_t h = 0; h < 4; h++)
        if (t[goal][h] < best) best = t[goal][h];
    return best;
}

// Plans start -> goal on the robot's map, drives it in the real maze and returns its time
// (0 = the route is wrong).
static uint32_t checkRoute(uint8_t goal, const RouteCost &c) {
    int count = planRoute(robotMap, 0, DIR_NORTH, goal, c, route, MAZE_MAX_CELLS);
    if (!check(count > 0, F("no route after exploration"))) return 0;

    uint8_t  cell    = 0;
    uint8_t  heading = DIR_NORTH;
    uint32_t time    = 0;
    for (int i = 0; i < count; i++) {
        uint8_t dir = (heading + route[i].turn + 4) & 3;
        time += stepCost(c, heading, dir) - c.cell;    // the turn alone
        heading = dir;
        for (uint8_t n = 0; n < route[i].cells; n++) {
            if (!check(!truth.hasWall(cell, heading), F("route goes through a wall"))) return 0;
            cell = truth.neighbour(cell, heading);
            time += c.cell;
        }
    }
    if (!check(cell == goal, F("route does not end at the goal"))) return 0;
    check(time == routeTime(robotMap, 0, DIR_NORTH, goal, true, c), F("routeTime differs from the route"));
    return time;
}

// Explores until no unvisited cell can be reached (every cell).
static bool exploreAll() {
    uint8_t  cell    = 0;
    uint8_t  heading = DIR_NORTH;
    uint16_t steps   = 0;

    while (true) {
        sense(cell, heading, steps == 0);
        robotMap.setVisited(cell);

        uint8_t dir;
        if (!nextExploreDir(robotMap, cell, heading, dir)) break;
        if (truth.hasWall(cell, dir)) return check(false, F("robot drove into a wall"));
        heading = dir;
        cell    = robotMap.neighbour(cell, dir);
        if (++steps > 600) return check(false, F("exploration does not finish"));
    }
    fullVisits += robotMap.visitedCount();
    return true;
}

// Like the mapping run with a known goal: only the cells a faster route could still pass
// through are explored (usefulUnvisited), until the known route is proven fastest.
static bool exploreTargeted() {
    uint8_t  cell    = 0;
    uint8_t  heading = DIR_NORTH;
    uint16_t steps   = 0;
    uint8_t  targets[MAZE_MASK_BYTES];

    while (true) {
        sense(cell, heading, steps == 0);
        robotMap.setVisited(cell);
        if (usefulUnvisited(robotMap, 0, DIR_NORTH, ROBOT_COST, targets) == 0) break;

        uint8_t dir;
        if (!nextExploreDir(robotMap, cell, heading, dir, targets))
            return check(false, F("useful cells left but none reachable"));
        if (truth.hasWall(cell, dir)) return check(false, F("robot drove into a wall"));
        heading = dir;
        cell    = robotMap.neighbour(cell, dir);
        if (++steps > 600) return check(false, F("targeted exploration does not finish"));
    }
    targetedVisits += robotMap.visitedCount();
    return true;
}

static void testRandomMaze(uint8_t size) {
    buildTruth(size, size);
    uint8_t goal = truth.cellCount() - 1;

    // Full exploration: the map must equal the real maze and the routes must be the best
    robotMap.reset(size);
    robotMap.setGoal(goal);
    check(planRoute(robotMap, 0, DIR_NORTH, goal, ROBOT_COST, route, MAZE_MAX_CELLS) == -1,
          F("route found in an unexplored maze"));
    check(!fastestRouteProven(robotMap, 0, DIR_NORTH, ROBOT_COST), F("route proven in an unexplored maze"));

    if (!exploreAll()) return;
    check(robotMap.visitedCount() == robotMap.cellCount(), F("not every cell visited"));

    bool same = true;
    for (uint8_t cell = 0; cell < robotMap.cellCount(); cell++)
        for (uint8_t dir = 0; dir < 4; dir++)
            if (robotMap.hasWall(cell, dir) != truth.hasWall(cell, dir)) same = false;
    check(same, F("map differs from the real maze"));
    check(fastestRouteProven(robotMap, 0, DIR_NORTH, ROBOT_COST), F("route not proven after full exploration"));
    check(checkRoute(goal, FEWEST_TURNS) == realBestTime(goal, FEWEST_TURNS), F("route is not the shortest"));
    check(checkRoute(goal, ROBOT_COST) == realBestTime(goal, ROBOT_COST), F("route is not the fastest"));

    // Targeted exploration: fewer cells, but the route must still be the true fastest one
    robotMap.reset(size);
    robotMap.setGoal(goal);
    if (!exploreTargeted()) return;
    check(fastestRouteProven(robotMap, 0, DIR_NORTH, ROBOT_COST), F("targeted: route not proven"));
    check(checkRoute(goal, ROBOT_COST) == realBestTime(goal, ROBOT_COST), F("targeted: route is not the fastest"));
}

// Every side of every cell known: all open, or all walls.
static void knowEverything(uint8_t size, bool wall) {
    robotMap.reset(size);
    for (uint8_t cell = 0; cell < robotMap.cellCount(); cell++)
        for (uint8_t dir = 0; dir < 4; dir++) robotMap.setWall(cell, dir, wall);
}

static void openSide(uint8_t x, uint8_t y, uint8_t dir) {
    robotMap.setWall(robotMap.cellAt(x, y), dir, false);
}

static void testRouteChoice() {
    // Open 3x3, facing North, to the opposite corner: one turn is enough.
    knowEverything(3, false);
    int count = planRoute(robotMap, 0, DIR_NORTH, 8, FEWEST_TURNS, route, MAZE_MAX_CELLS);
    check(count == 2 && route[0].turn == 0 && route[0].cells == 2 &&
          route[1].turn == 1 && route[1].cells == 2,
          F("open 3x3 should be F2 R F2"));

    // Driving straight first would need 3 turns; turning right first needs only 2.
    knowEverything(3, false);
    robotMap.setWall(robotMap.cellAt(0, 1), DIR_NORTH, true);
    robotMap.setWall(robotMap.cellAt(1, 1), DIR_EAST, true);
    count = planRoute(robotMap, 0, DIR_NORTH, 8, FEWEST_TURNS, route, MAZE_MAX_CELLS);
    check(count == 2 && route[0].turn == 1 && route[0].cells == 2 &&
          route[1].turn == -1 && route[1].cells == 2,
          F("fewest-turn route should be R F2 L F2"));

    check(planRoute(robotMap, 8, DIR_NORTH, 8, FEWEST_TURNS, route, MAZE_MAX_CELLS) == 0,
          F("start == goal should give 0 moves"));

    // 4x4, (0,0) to (2,2), two corridors:
    //   staircase  R F1 L F1 R F1 L F1  = 4 cells, 4 turns
    //   long way   F3 R F2 R F1         = 6 cells, 2 turns
    // Cheap turns take the staircase, slow turns the long way.
    knowEverything(4, true);
    openSide(0, 0, DIR_EAST);  openSide(1, 0, DIR_NORTH);
    openSide(1, 1, DIR_EAST);  openSide(2, 1, DIR_NORTH);
    openSide(0, 0, DIR_NORTH); openSide(0, 1, DIR_NORTH); openSide(0, 2, DIR_NORTH);
    openSide(0, 3, DIR_EAST);  openSide(1, 3, DIR_EAST);  openSide(2, 3, DIR_SOUTH);
    uint8_t goal = robotMap.cellAt(2, 2);

    count = planRoute(robotMap, 0, DIR_NORTH, goal, FEWEST_TURNS, route, MAZE_MAX_CELLS);
    check(count == 4 && route[0].turn == 1 && route[1].turn == -1 &&
          route[2].turn == 1 && route[3].turn == -1,
          F("cheap turns should take the staircase"));

    count = planRoute(robotMap, 0, DIR_NORTH, goal, ROBOT_COST, route, MAZE_MAX_CELLS);
    check(count == 3 && route[0].turn == 0 && route[0].cells == 3 &&
          route[1].turn == 1 && route[1].cells == 2 && route[2].turn == 1 && route[2].cells == 1,
          F("slow turns should take the long way F3 R F2 R F1"));
    check(routeTime(robotMap, 0, DIR_NORTH, goal, true, ROBOT_COST) == 6 * 80 + 2 * 300,
          F("long way should cost 6 cells + 2 turns"));
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println(F("MAZE LIBRARY TEST (motors are not used)"));

    testRouteChoice();

    const uint8_t sizes[] = {4, 9};
    for (uint8_t s = 0; s < 2; s++) {
        Serial.print(F("Random "));
        Serial.print(sizes[s]);
        Serial.print('x');
        Serial.print(sizes[s]);
        Serial.println(F(" mazes..."));
        for (uint8_t i = 1; i <= SEEDS_PER_SIZE; i++) {
            seed = (uint32_t)sizes[s] * 1000UL + i;
            unsigned int before = failures;
            testRandomMaze(sizes[s]);
            if (failures != before) {
                Serial.print(F("  in maze number "));
                Serial.println(i);
            }
        }
    }

    Serial.println(F("\nLast 9x9 map after targeted exploration (G = goal, x = not visited):"));
    printMaze(robotMap, Serial);

    unsigned long start = micros();
    int count = planRoute(robotMap, 0, DIR_NORTH, robotMap.goal(), ROBOT_COST, route, MAZE_MAX_CELLS);
    unsigned long took = micros() - start;
    Serial.print(F("Fastest route from bottom-left to G: "));
    printRoute(route, count, Serial);
    Serial.print(F("Route planning time: "));
    Serial.print(took);
    Serial.println(F(" us"));

    uint8_t targets[MAZE_MASK_BYTES];
    start = micros();
    usefulUnvisited(robotMap, 0, DIR_NORTH, ROBOT_COST, targets);
    took = micros() - start;
    Serial.print(F("usefulUnvisited time (once per explored cell): "));
    Serial.print(took);
    Serial.println(F(" us"));

    Serial.print(F("Cells visited in all random mazes: full exploration "));
    Serial.print(fullVisits);
    Serial.print(F(", targeted "));
    Serial.println(targetedVisits);

    Serial.println();
    Serial.print(checks);
    Serial.print(F(" checks, "));
    Serial.print(failures);
    Serial.println(F(" failed"));
    Serial.println(failures == 0 ? F("ALL TESTS PASSED") : F("TESTS FAILED"));
}

void loop() {}
