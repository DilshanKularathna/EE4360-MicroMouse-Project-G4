// Speed test: real wheel speed (cm/s) at each duty, for the smooth-turn design.
//   pio run -e speed_test -t upload
//
// For each duty in SPEED_DUTIES:
//   1. hand signal (cover the front sensor, take the hand away, 3 s)
//   2. duty steps from 0 to the test duty at once (step response = how fast the motors speed up),
//      gyro holds the heading (same steering as StraightMove, no walls)
//   3. after RUN_CM, or a front wall closer than FRONT_STOP_CM, the motors are switched off and
//      the robot coasts to a stop (coast distance and time are measured)
//   4. carry the robot back to the start for the next duty
//
// Needs a clear straight line of RUN_CM + about 15 cm (coasting). Open floor is best; in the
// maze use the longest straight corridor.
//
// Output:
//   v t=<ms> d=<cm> L=<cm/s> R=<cm/s> yaw=<deg>      every SAMPLE_MS while driving
//   SPEED duty=.. vL=.. vR=.. v=.. ticksL/s=.. ticksR/s=.. t90=.. d90=.. coast=.. coastMs=..

#include <Arduino.h>
#include "config.h"
#include "globals.h"
#include "MotorDriver.h"
#include "Ultrasonic.h"
#include "Gyro.h"
#include "Sensing.h"

float frontDist, leftDist, rightDist;   // used by the Ultrasonic library

#ifndef RUN_CM
#define RUN_CM 75.0f            // driven distance per duty (3 cells)
#endif
#define FRONT_STOP_CM 20.0f     // safety: stop early for a wall this close
#define SAMPLE_MS     20        // speed sample period
#define PRINT_EVERY   2         // print every 2nd sample (40 ms)
#define STEER_MAX     8.0f      // duty %
#define HEAD_KP       2.0f      // same as the speed rows
#define HEAD_KD       0.03f
#define FF_STEER      1.0f      // ffHigh of the speed rows (motor mismatch)
#define TIMEOUT_MS    5000

static const float SPEED_DUTIES[] = {35.0f, 50.0f, 60.0f};
static const uint8_t N_DUTIES = sizeof(SPEED_DUTIES) / sizeof(SPEED_DUTIES[0]);

#define MAX_SAMPLES 250
static float sampT[MAX_SAMPLES];   // ms since start
static float sampD[MAX_SAMPLES];   // cm driven (average of both wheels)
static float sampL[MAX_SAMPLES];   // cm/s
static float sampR[MAX_SAMPLES];

static void readCounts(long &l, long &r) {
    noInterrupts();
    l = leftEncoderCount;
    r = rightEncoderCount;
    interrupts();
}

static void runDuty(float duty) {
    Serial.println();
    Serial.print(F("===== SPEED TEST duty=")); Serial.print(duty, 0);
    Serial.print(F("  run=")); Serial.print(RUN_CM, 0); Serial.println(F(" cm ====="));
    waitForHandSignal();
    if (gyroReady() && !gyroCalibrate(300)) Serial.println(F("Warning: robot moved during gyro calibration"));

    gyroResetYaw();
    resetEncoders();
    long pl = 0, pr = 0;
    int n = 0;
    unsigned long start = millis();
    unsigned long lastSample = start;
    unsigned long lastFront = start;
    bool frontStop = false;

    // ---- drive ----
    while (true) {
        if (gyroReady()) gyroUpdate();
        unsigned long now = millis();

        float steer = HEAD_KP * gyroYaw() + HEAD_KD * gyroRate() + FF_STEER;
        steer = constrain(steer, -STEER_MAX, STEER_MAX);
        setMotors(duty - steer, duty + steer);

        if (now - lastSample >= SAMPLE_MS) {
            long l, r;
            readCounts(l, r);
            float dt = (now - lastSample) / 1000.0f;
            lastSample = now;
            float vL = labs(l - pl) * CM_PER_COUNT / dt;
            float vR = labs(r - pr) * CM_PER_COUNT / dt;
            pl = l; pr = r;
            float d = (labs(l) + labs(r)) * 0.5f * CM_PER_COUNT;
            if (n < MAX_SAMPLES) {
                sampT[n] = now - start; sampD[n] = d; sampL[n] = vL; sampR[n] = vR;
                if (n % PRINT_EVERY == 0) {
                    Serial.print(F("v t="));  Serial.print(now - start);
                    Serial.print(F(" d="));   Serial.print(d, 1);
                    Serial.print(F(" L="));   Serial.print(vL, 1);
                    Serial.print(F(" R="));   Serial.print(vR, 1);
                    Serial.print(F(" yaw=")); Serial.println(gyroYaw(), 1);
                }
                n++;
            }
            if (d >= RUN_CM) break;
        }

        // front sensor every 100 ms only (each read blocks up to 9 ms)
        if (now - lastFront >= 100) {
            lastFront = now;
            float f = readUltrasonic(PIN_ULTRA_FRONT_TRIG, PIN_ULTRA_FRONT_ECHO);
            if (f > 0.5f && f < FRONT_STOP_CM) { frontStop = true; break; }
        }
        if (now - start > TIMEOUT_MS) break;
    }

    // ---- coast to a stop ----
    stopMotors();
    long cl0, cr0;
    readCounts(cl0, cr0);
    unsigned long coastStart = millis();
    unsigned long lastMove = coastStart;
    long ql = cl0, qr = cr0;
    while (millis() - lastMove < 150 && millis() - coastStart < 2000) {
        if (gyroReady()) gyroUpdate();
        long l, r;
        readCounts(l, r);
        if (l != ql || r != qr) { ql = l; qr = r; lastMove = millis(); }
    }
    float coastCm = (labs(ql - cl0) + labs(qr - cr0)) * 0.5f * CM_PER_COUNT;
    unsigned long coastMs = lastMove - coastStart;

    // ---- steady speed: samples in the second half of the distance ----
    float dEnd = (n > 0) ? sampD[n - 1] : 0.0f;
    float sumL = 0, sumR = 0;
    int cnt = 0;
    for (int i = 0; i < n; i++) {
        if (sampD[i] >= dEnd * 0.5f) { sumL += sampL[i]; sumR += sampR[i]; cnt++; }
    }
    float vL = cnt ? sumL / cnt : 0.0f;
    float vR = cnt ? sumR / cnt : 0.0f;
    float v  = (vL + vR) * 0.5f;

    // ---- time / distance to reach 90 % of the steady speed ----
    float t90 = -1, d90 = -1;
    for (int i = 0; i < n; i++) {
        if ((sampL[i] + sampR[i]) * 0.5f >= 0.9f * v) { t90 = sampT[i]; d90 = sampD[i]; break; }
    }

    if (frontStop) Serial.println(F("  stopped early: wall ahead (steady speed may be low)"));
    if (cnt < 5)   Serial.println(F("  few steady samples: use a longer RUN_CM"));
    Serial.print(F("SPEED duty="));    Serial.print(duty, 0);
    Serial.print(F(" vL="));           Serial.print(vL, 1);
    Serial.print(F(" vR="));           Serial.print(vR, 1);
    Serial.print(F(" v="));            Serial.print(v, 1);
    Serial.print(F(" ticksL/s="));     Serial.print(vL / CM_PER_COUNT, 0);
    Serial.print(F(" ticksR/s="));     Serial.print(vR / CM_PER_COUNT, 0);
    Serial.print(F(" t90ms="));        Serial.print(t90, 0);
    Serial.print(F(" d90cm="));        Serial.print(d90, 1);
    Serial.print(F(" driven="));       Serial.print(dEnd, 1);
    Serial.print(F(" coastCm="));      Serial.print(coastCm, 1);
    Serial.print(F(" coastMs="));      Serial.print(coastMs);
    Serial.print(F(" yawEnd="));       Serial.println(gyroYaw(), 1);
}

void setup() {
    Serial.begin(115200);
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
    if (!gyroBegin()) Serial.println(F("MPU-6050 NOT FOUND - heading hold off"));
    else gyroCalibrate();

    for (uint8_t i = 0; i < N_DUTIES; i++) runDuty(SPEED_DUTIES[i]);
    Serial.println();
    Serial.println(F("Speed test done. Copy the SPEED lines."));
}

void loop() {}
