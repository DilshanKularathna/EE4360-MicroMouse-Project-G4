// Self-test of the maze library on the Mega. Motors and sensors are not used.
//   pio run -e maze_test -t upload
// Open the serial monitor (115200). The last line must say ALL TESTS PASSED.
//
// A random "real" maze is generated, a simulated robot explores it with the library,
// and the result is compared with the real maze.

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

// Shortest distance in the real maze, calculated differently from the library.
static uint8_t realDistance(uint8_t from, uint8_t to) {
    uint8_t dist[MAZE_MAX_CELLS];
    memset(dist, 255, sizeof(dist));
    dist[from] = 0;
    for (uint8_t pass = 0; pass < truth.cellCount(); pass++)
        for (uint8_t cell = 0; cell < truth.cellCount(); cell++) {
            if (dist[cell] == 255) continue;
            for (uint8_t dir = 0; dir < 4; dir++) {
                if (truth.hasWall(cell, dir)) continue;
                uint8_t next = truth.neighbour(cell, dir);
                if (dist[cell] + 1 < dist[next]) dist[next] = dist[cell] + 1;
            }
        }
    return dist[to];
}

static bool exploreAll() {
    uint8_t  cell    = 0;
    uint8_t  heading = DIR_NORTH;
    uint16_t steps   = 0;

    while (true) {
        sense(cell, heading, steps == 0);
        robotMap.setVisited(cell);

        uint8_t dir;
        if (!nextExploreDir(robotMap, cell, heading, dir)) return true;
        if (truth.hasWall(cell, dir)) return check(false, F("robot drove into a wall"));
        heading = dir;
        cell    = robotMap.neighbour(cell, dir);
        if (++steps > 600) return check(false, F("exploration does not finish"));
    }
}

static void testRandomMaze(uint8_t size) {
    buildTruth(size, size);
    robotMap.reset(size);
    uint8_t goal = robotMap.cellCount() - 1;
    robotMap.setGoal(goal);

    check(planRoute(robotMap, 0, DIR_NORTH, goal, route, MAZE_MAX_CELLS) == -1,
          F("route found in an unexplored maze"));
    check(!shortestRouteProven(robotMap, 0), F("route proven in an unexplored maze"));

    if (!exploreAll()) return;
    check(robotMap.visitedCount() == robotMap.cellCount(), F("not every cell visited"));

    bool same = true;
    for (uint8_t cell = 0; cell < robotMap.cellCount(); cell++)
        for (uint8_t dir = 0; dir < 4; dir++)
            if (robotMap.hasWall(cell, dir) != truth.hasWall(cell, dir)) same = false;
    check(same, F("map differs from the real maze"));
    check(shortestRouteProven(robotMap, 0), F("route not proven after full exploration"));

    int count = planRoute(robotMap, 0, DIR_NORTH, goal, route, MAZE_MAX_CELLS);
    if (!check(count > 0, F("no route after exploration"))) return;

    uint8_t  cell    = 0;
    uint8_t  heading = DIR_NORTH;
    uint16_t length  = 0;
    for (int i = 0; i < count; i++) {
        heading = (heading + route[i].turn + 4) & 3;
        for (uint8_t c = 0; c < route[i].cells; c++) {
            if (!check(!truth.hasWall(cell, heading), F("route goes through a wall"))) return;
            cell = truth.neighbour(cell, heading);
            length++;
        }
    }
    check(cell == goal, F("route does not end at the goal"));
    check(length == realDistance(0, goal), F("route is not the shortest"));
}

static void openEverything(uint8_t size) {
    robotMap.reset(size);
    for (uint8_t cell = 0; cell < robotMap.cellCount(); cell++)
        for (uint8_t dir = 0; dir < 4; dir++) robotMap.setWall(cell, dir, false);
}

static void testFewestTurns() {
    // Open 3x3, facing North, to the opposite corner: one turn is enough.
    openEverything(3);
    int count = planRoute(robotMap, 0, DIR_NORTH, 8, route, MAZE_MAX_CELLS);
    check(count == 2 && route[0].turn == 0 && route[0].cells == 2 &&
          route[1].turn == 1 && route[1].cells == 2,
          F("open 3x3 should be F2 R F2"));

    // Driving straight first would need 3 turns; turning right first needs only 2.
    openEverything(3);
    robotMap.setWall(robotMap.cellAt(0, 1), DIR_NORTH, true);
    robotMap.setWall(robotMap.cellAt(1, 1), DIR_EAST, true);
    count = planRoute(robotMap, 0, DIR_NORTH, 8, route, MAZE_MAX_CELLS);
    check(count == 2 && route[0].turn == 1 && route[0].cells == 2 &&
          route[1].turn == -1 && route[1].cells == 2,
          F("fewest-turn route should be R F2 L F2"));

    check(planRoute(robotMap, 8, DIR_NORTH, 8, route, MAZE_MAX_CELLS) == 0,
          F("start == goal should give 0 moves"));
}

void setup() {
    Serial.begin(115200);
    delay(1000);
    Serial.println(F("MAZE LIBRARY TEST (motors are not used)"));

    testFewestTurns();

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

    Serial.println(F("\nLast 9x9 map as explored (G = goal):"));
    printMaze(robotMap, Serial);

    unsigned long start = micros();
    int count = planRoute(robotMap, 0, DIR_NORTH, robotMap.goal(), route, MAZE_MAX_CELLS);
    unsigned long took = micros() - start;
    Serial.print(F("Route from bottom-left to G: "));
    printRoute(route, count, Serial);
    Serial.print(F("Route planning time: "));
    Serial.print(took);
    Serial.println(F(" us"));

    Serial.println();
    Serial.print(checks);
    Serial.print(F(" checks, "));
    Serial.print(failures);
    Serial.println(F(" failed"));
    Serial.println(failures == 0 ? F("ALL TESTS PASSED") : F("TESTS FAILED"));
}

void loop() {}
