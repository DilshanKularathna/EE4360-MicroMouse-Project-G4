// Goal run with on-the-go turns, on the map saved by the mapping run (EEPROM).
//   pio run -e otg_goal   -t upload     (duty 35 everywhere)
//   pio run -e otg_goal50 -t upload     (duty 50 everywhere)
//
// Needs a saved map of the same size (MAZE_SIZE, default 9): map first with env:maze_explore.
// Uploading this firmware does not erase the map (EEPROM is kept).
// Each hand signal: robot in the start cell (bottom-left) facing North -> no-touch centring on
// the back and left walls -> the route to the goal without stopping -> result + log.
// The route is the same one the normal goal run takes (planRoute with the ROUTE_* costs).

#include <Arduino.h>
#include "config.h"
#include "globals.h"
#include "MotorDriver.h"
#include "StatusLed.h"
#include "Ultrasonic.h"
#include "Gyro.h"
#include "Sensing.h"
#include "Turns.h"
#include "StraightMove.h"
#include "Maze.h"
#include "MazeStore.h"
#include "MazePrint.h"
#include "MazeNav.h"
#include "Explore.h"
#include "OtgRoute.h"
#include "OtgLogStore.h"

float frontDist, leftDist, rightDist;   // used by the Ultrasonic library

#ifndef MAZE_SIZE
#define MAZE_SIZE 9
#endif

static bool mapOk = false;

void setup() {
    ledBegin();       // status LED pin driven LOW from the start (not floating)
    Serial.begin(115200);
    delay(500);
    otgLogDump();   // last run saved in EEPROM (tools/dump_log.ps1 catches it)
    pinMode(PIN_LEFT_RPWM, OUTPUT);
    pinMode(PIN_LEFT_LPWM, OUTPUT);
    pinMode(PIN_RIGHT_RPWM, OUTPUT);
    pinMode(PIN_RIGHT_LPWM, OUTPUT);
    stopMotors();
    initEncoders();
    pinMode(PIN_ULTRA_FRONT_TRIG, OUTPUT);
    pinMode(PIN_ULTRA_FRONT_ECHO, INPUT);
    pinMode(PIN_ULTRA_LEFT_TRIG, OUTPUT);
    pinMode(PIN_ULTRA_LEFT_ECHO, INPUT);
    pinMode(PIN_ULTRA_RIGHT_TRIG, OUTPUT);
    pinMode(PIN_ULTRA_RIGHT_ECHO, INPUT);

    mazeOpt.size          = MAZE_SIZE;
    mazeOpt.deadEndCentre = true;    // startOfRun(): no-touch centring on the back and left walls

    Serial.println(F("Calibrating gyro, keep the robot still..."));
    if (!gyroBegin()) { Serial.println(F("MPU-6050 NOT FOUND - cannot run")); return; }
    gyroCalibrate();

    mapOk = mazeLoad(mazeMap) && mazeMap.goal() != MAZE_NO_CELL && mazeMap.size() == MAZE_SIZE;
    if (!mapOk) {
        Serial.print(F("No saved "));  Serial.print(MAZE_SIZE); Serial.print('x'); Serial.print(MAZE_SIZE);
        Serial.println(F(" map with a goal in EEPROM: run the mapping first (env:maze_explore)."));
    }
}

void loop() {
    if (!mapOk || !gyroReady()) { delay(1000); return; }

    Serial.println();
    Serial.println(F("=== GOAL RUN WITH ON-THE-GO TURNS ==="));
    printMaze(mazeMap, Serial);
    int n = planGoalRoute();
    if (n < 0) {
        Serial.println(F("No known route to the goal - run the mapping again"));
        mapOk = false;
        return;
    }
    OtgParams p = otgDefaultParams();
    otgPrintParams(p);
    Serial.println(F("Place the robot in the start cell (bottom-left) facing North, then hand signal."));
    waitForHandSignal();
    startOfRun();

    const OtgRouteResult &r = otgDriveRoute(mazeMap, 0, DIR_NORTH, mazeRoute, n, p);
    otgPrintLog();
    if (OTG_TELEPLOT) otgPrintTeleplot();
    otgPrintRouteResult(r);
    otgLogSaveRoute(r);   // EEPROM copy, read later with tools/dump_log.ps1
    Serial.println(F("Put the robot back on the start for another run (or press reset)."));
}
