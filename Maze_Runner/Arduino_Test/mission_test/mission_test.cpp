// Full-run test (lib/Mission): small 4x4 maze -> special cell -> line following.
// The 9x9 maze stage will be added here once these two work.
//
// MISSION_STAGE (build flag, platformio.ini):
//   0  stages 1 + 2 in a row: start in the bottom-left cell of the 4x4 facing North, one hand
//      signal; maps until the special cell, saves the map (EEPROM slot 1), follows the line, stops
//   1  stage 1 only: maps until the special cell and stops on it
//   2  stage 2 only: place the robot on the special cell (on / just before the second white
//      strip, facing the line), hand signal; finds the line, follows it, stops at its end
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
#include "Gyro.h"
#include "LineFollower.h"
#include "Sensing.h"
#include "StraightMove.h"
#include "MazeNav.h"
#include "Mission.h"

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

void setup() {
    Serial.begin(115200);
    delay(1000);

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
    } else {
        bool ok = missionSmallAndLine(SMALL_MAZE_SIZE);
        Serial.println(ok ? F("=== SMALL MAZE + LINE DONE ===") : F("=== RUN STOPPED ==="));
    }
    stopMotors();
    Serial.println(F("Press reset for another run."));
}
