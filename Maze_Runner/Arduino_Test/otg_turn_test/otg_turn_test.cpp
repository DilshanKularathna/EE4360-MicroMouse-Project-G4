// On-the-go turn test (lib/OtgTurn). Repeats until reset: hand signal -> centring -> run -> result.
//   pio run -e otg_turn_right   -t upload     (duty 35, right turn)
//   pio run -e otg_turn_left    -t upload
//   pio run -e otg_turn_right50 -t upload     (duty 50)
//   pio run -e otg_turn_left50  -t upload
//
// Layout: start cell with a wall BEHIND the robot and at least one side wall, facing along a
// corridor. The turn cell is OTG_APPROACH_CELLS cells ahead (default 2), then OTG_EXIT_CELLS
// cells (default 2) after the turn. Place the robot roughly in the middle of the start cell:
// before each run it centres itself on the back wall and a side wall (no touch, OTG_START_CENTRE),
// so hand placement does not matter. With no walls (open floor) the centring is skipped.
// Settings: lib/OtgTurn/OtgTurnConfig.h (override with build flags).
//
// Note after each run, next to the OTG RESULT line: did a tyre or corner touch anything, where?

#include <Arduino.h>
#include "config.h"
#include "globals.h"
#include "MotorDriver.h"
#include "Ultrasonic.h"
#include "Gyro.h"
#include "Sensing.h"
#include "Turns.h"
#include "MazeNav.h"
#include "OtgTurn.h"
#include "OtgLogStore.h"

float frontDist, leftDist, rightDist;   // used by the Ultrasonic library

// Centre in the start cell: turn to the back wall (forward position), then to a side wall
// (sideways position), then back to the start heading. Same as startCentre() in MazeNav, but it
// picks whichever side has a wall. Returns the start heading (gyro degrees).
static float centreStart() {
    float f, l, r;
    senseMedian(f, l, r);
    bool wallL = l < WALL_THRESHOLD;
    bool wallR = r < WALL_THRESHOLD;
    Serial.print(F("Start: L=")); Serial.print(l, 1);
    Serial.print(F(" F="));       Serial.print(f, 1);
    Serial.print(F(" R="));       Serial.println(r, 1);

    turnBy(180.0f);                          // face the back wall
    centreOnFrontWall(F("back"));
    if (wallL) {                             // facing back, the start's left wall is on the right
        turnBy(90.0f);
        centreOnFrontWall(F("left"));
        turnBy(90.0f);
    } else if (wallR) {
        turnBy(-90.0f);
        centreOnFrontWall(F("right"));
        turnBy(-90.0f);
    } else {
        Serial.println(F("  no side wall - sideways position not centred"));
        turnBy(180.0f);
    }
    gyroWait(200);
    senseMedian(f, l, r);
    Serial.print(F("Centred: L=")); Serial.print(l, 1);
    Serial.print(F(" R="));         Serial.print(r, 1);
    Serial.print(F(" yawErr="));    Serial.println(gyroYaw() - headingRef, 1);
    return headingRef;
}

void setup() {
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

    Serial.println(F("Calibrating gyro, keep the robot still..."));
    if (!gyroBegin()) Serial.println(F("MPU-6050 NOT FOUND - cannot run the test"));
}

void loop() {
    if (!gyroReady()) { delay(1000); return; }

    Serial.println();
    Serial.print(F("===== ON-THE-GO TURN TEST  "));
    Serial.print(OTG_DIR > 0 ? F("RIGHT") : OTG_DIR < 0 ? F("LEFT") : F("STRAIGHT (no turn)"));
    Serial.print(F("  approach="));  Serial.print(OTG_APPROACH_CELLS);
    Serial.print(F(" cells  exit="));  Serial.print(OTG_EXIT_CELLS);
    Serial.println(F(" cells ====="));
    OtgParams p = otgDefaultParams();
    otgPrintParams(p);

    waitForHandSignal();
    if (!gyroCalibrate(300)) Serial.println(F("Warning: robot moved during gyro calibration"));
    gyroResetYaw();
    headingRef = 0.0f;

    float yaw0 = OTG_START_CENTRE ? centreStart() : 0.0f;

    OtgResult r = otgRun(OTG_DIR, OTG_APPROACH_CELLS, OTG_EXIT_CELLS, p, yaw0);
    otgPrintLog();
    if (OTG_TELEPLOT) otgPrintTeleplot();
    otgPrintResult(r, OTG_DIR);
    otgLogSaveTurn(r, OTG_DIR);   // EEPROM copy, read later with tools/dump_log.ps1
    Serial.println(F("Put the robot back on the start for another run (or press reset)."));
}
