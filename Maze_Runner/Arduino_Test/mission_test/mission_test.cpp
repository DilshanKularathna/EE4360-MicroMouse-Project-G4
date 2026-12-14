// Full-run test (lib/Mission): small 4x4 maze -> special cell -> line following.
// The 9x9 maze stage will be added here once these two work.
//
// MISSION_STAGE (build flag, platformio.ini):
//   0  competition firmware: the DIP switch picks the run (missionMain(), see Mission.h);
//      all off = 4x4 -> line -> 9x9 mapping, SW2 = speed runs on the saved 9x9 map
//   1  stage 1 only: maps until the special cell and stops on it
//   2  stage 2 only: place the robot on the special cell (on / just before the second white
//      strip, facing the line), hand signal; finds the line, follows it, stops at its end
//   3  stage 3 only: place the robot on the end special cell facing the 9x9, hand signal
//   4  stages 1 + 2 in a row only (the old mission_full)
// Press reset for another run.
//
//   pio run -e mission_full  -t upload
//   pio run -e mission_small -t upload
//   pio run -e mission_line  -t upload

#include <Arduino.h>
#include "config.h"
#include "globals.h"
#include "Ultrasonic.h"
#include "MotorDriver.h"
#include "StatusLed.h"
#include "Gyro.h"
#include "LineFollower.h"
#include "Sensing.h"
#include "StraightMove.h"
#include "MazeNav.h"
#include "Mission.h"
#include "EventLog.h"

float frontDist, leftDist, rightDist;   // used by the Ultrasonic library

#ifndef MISSION_STAGE
#define MISSION_STAGE 0
#endif
#ifndef SMALL_MAZE_SIZE
#define SMALL_MAZE_SIZE 4
#endif
// No-touch centring at dead ends and the start (as in env:maze_explore)
#ifndef DEADEND_CENTER
#define DEADEND_CENTER 1
#endif
// 1 = at a dead end: centre on the end wall, then ONE 180 turn (instead of 90 + side centring + 90)
#ifndef DEADEND_U180
#define DEADEND_U180 0
#endif

void setup() {
    elogStackPaint(); // stack check for the run log (lib/EventLog)
    ledBegin();       // status LED pin driven LOW from the start (not floating)
    Serial.begin(115200);
    delay(1000);
    elogDump();       // run log of the last run (lib/EventLog): plug in USB + tools/dump_log.ps1
#if MISSION_STAGE != 0 && MISSION_STAGE != 5 && MISSION_STAGE != 6
    elogEnable();     // stages 0, 5 and 6 decide from the DIP switch
#endif

    initEncoders();
    lineBegin();

    if (!gyroBegin()) {
        Serial.println(F("MPU-6050 NOT FOUND: no heading hold, encoder turns"));
    } else {
        Serial.println(F("Calibrating gyro, keep the robot still..."));
        if (!gyroCalibrate()) Serial.println(F("Warning: robot moved during gyro calibration"));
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

    mazeOpt.deadEndCentre = DEADEND_CENTER;
    mazeOpt.deadEnd180    = DEADEND_U180;

    Serial.println(F("========================================"));
    Serial.print(F("MISSION TEST - stage ")); Serial.println(MISSION_STAGE);
    Serial.println(F("========================================"));
}

void loop() {
    static bool done = false;
    if (done) return;
    done = true;

    if (MISSION_STAGE == 1) {
        missionSmallMaze(SMALL_MAZE_SIZE);
    } else if (MISSION_STAGE == 2) {
        Serial.println(F("Place the robot on the special cell facing the line, then hand signal."));
        waitForHandSignal();
        missionLine(false);
    } else if (MISSION_STAGE == 3) {
        missionMainMaze(false);
    } else if (MISSION_STAGE == 6) {
        missionRunMain();                  // complete run: 4x4 -> line -> 9x9 mapping / fast run (DIP)
    } else if (MISSION_STAGE == 5) {
        missionLineMain();                 // line start -> 9x9, mapping / fast run by DIP SW1-SW3
    } else if (MISSION_STAGE == 4) {
        bool ok = missionSmallAndLine(SMALL_MAZE_SIZE);
        Serial.println(ok ? F("=== SMALL MAZE + LINE DONE ===") : F("=== RUN STOPPED ==="));
    } else {
        missionMain();                     // DIP switch picks the run (lib/Mission/Mission.h)
    }
    stopMotors();
    Serial.println(F("Press reset for another run."));
}
