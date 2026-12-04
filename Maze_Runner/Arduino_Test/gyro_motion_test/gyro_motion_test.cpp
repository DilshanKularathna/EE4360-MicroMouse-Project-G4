// Gyro motion test: where does the gyro heading error in the on-the-go goal run come from?
//   pio run -e gyro_motion_test -t upload
// (The robot standing still drifts only 0.33 deg/min, but the goal run was ~9 deg off after 19 s.)
//
// TEST A - motors on, wheels in the air (robot on a box, wheels free). One hand signal, then
//   for DLPF off (register 0x1A = 0, what the robot uses now) and DLPF 3 (44 Hz):
//     10 s still -> 20 s both motors at TEST_DUTY (no steering) -> 10 s still
//   The robot does not rotate, so any yaw change while the motors run = gyro error caused by the
//   motors (vibration / supply noise).
//   Result line:  GYRO A dlpf=.. still1=..deg/s motors=..deg/s still2=..deg/s
//
// TEST B - turn scale, right and left separately (on the floor, in a dead-end cell, facing OUT).
//   Each hand signal: back into the wall (squares the robot, gyro reset) -> N_TURNS turns of 90
//   deg on the spot (right, then next time left) -> back into the wall again. The second
//   squaring prints how far the gyro was off; divided by N_TURNS = error per 90 deg turn.
//   Result line:  GYRO B dir=R turns=8 gyroOff=..deg perTurn=..deg
//   + gyroOff = after the turns the gyro reads more clockwise than the robot really is.
//   Do at least 2 right and 2 left (it alternates R, L, R, L ...).
//
// Output also goes to tools/serial_log.txt with tools/watch_serial.ps1.

#include <Arduino.h>
#include <Wire.h>
#include "config.h"
#include "globals.h"
#include "MotorDriver.h"
#include "Ultrasonic.h"
#include "Gyro.h"
#include "Sensing.h"
#include "Turns.h"
#include "MazeNav.h"

float frontDist, leftDist, rightDist;   // used by the Ultrasonic library

#ifndef TEST_DUTY
#define TEST_DUTY 40.0f      // motor duty in test A (the on-the-go cruise duty)
#endif
#ifndef N_TURNS
#define N_TURNS 8            // turns per test B run (8 = two full turns)
#endif
#define STILL_MS  10000UL
#define MOTOR_MS  20000UL
#define PRINT_MS  1000UL

static void setDlpf(uint8_t cfg) {
    Wire.beginTransmission(0x68);
    Wire.write(0x1A);        // CONFIG: DLPF_CFG in bits 0-2
    Wire.write(cfg & 7);
    Wire.endTransmission();
    delay(50);
}

// Runs one phase, keeps the gyro updated, prints yaw once a second. Returns the yaw change (deg).
static float phase(const __FlashStringHelper *name, unsigned long ms, float duty) {
    Serial.print(F("  phase ")); Serial.print(name); Serial.print(F(" ("));
    Serial.print(ms / 1000); Serial.println(F(" s)"));
    if (duty > 0.0f) setMotors(duty, duty);
    float y0 = gyroYaw();
    unsigned long t0 = millis(), lastPrint = t0;
    while (millis() - t0 < ms) {
        gyroUpdate();
        if (millis() - lastPrint >= PRINT_MS) {
            lastPrint = millis();
            Serial.print(F("  a ")); Serial.print(name);
            Serial.print(F(" t=")); Serial.print((millis() - t0) / 1000.0f, 0);
            Serial.print(F(" yaw=")); Serial.print(gyroYaw() - y0, 2);
            Serial.print(F(" rate=")); Serial.println(gyroRate(), 2);
        }
    }
    stopMotors();
    if (duty > 0.0f) {   // let the wheels spin down before the next still phase
        unsigned long s = millis();
        while (millis() - s < 1000) gyroUpdate();
    }
    return gyroYaw() - y0;
}

static void testA() {
    Serial.println();
    Serial.println(F("===== GYRO TEST A: robot on a box, WHEELS FREE, then hand signal ====="));
    waitForHandSignal();
    const uint8_t cfgs[2] = {0, 3};
    for (uint8_t i = 0; i < 2; i++) {
        setDlpf(cfgs[i]);
        Serial.print(F("DLPF ")); Serial.print(cfgs[i]); Serial.println(F(": calibrating, keep still..."));
        if (!gyroCalibrate()) Serial.println(F("  Warning: moved during calibration"));
        gyroResetYaw();
        float a = phase(F("still1"), STILL_MS, 0.0f);
        float b = phase(F("motors"), MOTOR_MS, TEST_DUTY);
        float c = phase(F("still2"), STILL_MS, 0.0f);
        Serial.print(F("GYRO A dlpf=")); Serial.print(cfgs[i]);
        Serial.print(F(" duty="));       Serial.print(TEST_DUTY, 0);
        Serial.print(F(" still1="));     Serial.print(a / (STILL_MS / 1000.0f), 4);
        Serial.print(F("deg/s motors=")); Serial.print(b / (MOTOR_MS / 1000.0f), 4);
        Serial.print(F("deg/s still2=")); Serial.print(c / (STILL_MS / 1000.0f), 4);
        Serial.println(F("deg/s"));
    }
    setDlpf(0);   // back to what the robot uses now, for test B
    gyroCalibrate();
    gyroResetYaw();
    headingRef = 0.0f;
}

static void testB(int8_t dir) {
    Serial.println();
    Serial.print(F("===== GYRO TEST B: "));
    Serial.print(dir > 0 ? F("RIGHT") : F("LEFT"));
    Serial.println(F(" turns. Robot in a dead-end cell facing OUT, then hand signal ====="));
    waitForHandSignal();
    Serial.println(F("  squaring on the back wall (start):"));
    if (!squareOnBackWall()) { Serial.println(F("  no wall behind - put the robot in a dead end")); return; }
    gyroWait(300);
    for (uint8_t i = 0; i < N_TURNS; i++) {
        turnBy(dir * 90.0f);
        gyroWait(150);
    }
    float residual = gyroYaw() - headingRef;   // turn tolerance left over (does not affect gyroOff)
    gyroWait(300);
    Serial.println(F("  squaring on the back wall (end):"));
    float before = gyroYaw() - headingRef;
    float cm = 0.0f;
    if (!backIntoWall(cm)) { Serial.println(F("  no wall behind at the end - result lost")); return; }
    float off = gyroYaw() - headingRef;        // robot is square again: what is left = gyro error
    // the same steps squareOnBackWall does after squaring (fresh bias, reset, back to the centre)
    gyroCalibrate();
    gyroResetYaw();
    headingRef = 0.0f;
    driveStraightCm(BUMP_TO_CENTER_CM);
    Serial.print(F("GYRO B dir="));   Serial.print(dir > 0 ? 'R' : 'L');
    Serial.print(F(" turns="));       Serial.print(N_TURNS);
    Serial.print(F(" residual="));    Serial.print(residual, 2);
    Serial.print(F(" beforeSquare=")); Serial.print(before, 2);
    Serial.print(F(" gyroOff="));     Serial.print(off, 2);
    Serial.print(F("deg perTurn="));  Serial.print(off / N_TURNS, 3);
    Serial.println(F("deg"));
}

void setup() {
    Serial.begin(115200);
    delay(500);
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

    Serial.println(F("GYRO MOTION TEST - calibrating gyro, keep the robot still..."));
    if (!gyroBegin()) { Serial.println(F("MPU-6050 NOT FOUND - cannot run")); while (true) {} }
    gyroCalibrate();
    testA();
}

void loop() {
    static int8_t dir = 1;
    testB(dir);
    dir = -dir;
}
