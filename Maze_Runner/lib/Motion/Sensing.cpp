#include "EventLog.h"
#include "Sensing.h"
#include "config.h"
#include "Ultrasonic.h"
#include "Gyro.h"

// Waits while keeping the gyro heading up to date (no long gaps between gyro updates).
void gyroWait(unsigned long ms) {
    unsigned long start = millis();
    do {
        if (gyroReady()) gyroUpdate();
    } while (millis() - start < ms);
}

// Same as readAllSensors(), but the gyro keeps updating during the pauses.
void readAllSensorsGyro() {
    frontDist = readUltrasonic(PIN_ULTRA_FRONT_TRIG, PIN_ULTRA_FRONT_ECHO);
    gyroWait(30);
    rightDist = readUltrasonic(PIN_ULTRA_RIGHT_TRIG, PIN_ULTRA_RIGHT_ECHO);
    gyroWait(30);
    leftDist = readUltrasonic(PIN_ULTRA_LEFT_TRIG, PIN_ULTRA_LEFT_ECHO);
    gyroWait(30);
}

float median3(const float *v) {
    float a = v[0], b = v[1], c = v[2];
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}

// Three readings of every sensor, median of each: one bad echo cannot add or remove a wall.
void senseMedian(float &f, float &l, float &r) {
    float fv[3], lv[3], rv[3];
    for (uint8_t i = 0; i < 3; i++) {
        readAllSensorsGyro();
        fv[i] = frontDist;
        lv[i] = leftDist;
        rv[i] = rightDist;
    }
    f = frontDist = median3(fv);   // moveForwardPID starts from these
    l = leftDist  = median3(lv);
    r = rightDist = median3(rv);
}

// Positive = robot is too close to the right wall (needs to turn left).
float wallError(float l, float r) {
    bool wallL = l < WALL_THRESHOLD;
    bool wallR = r < WALL_THRESHOLD;

    if (wallL && wallR) return l - r;
    if (wallR)          return WALL_CENTER_CM - r;
    if (wallL)          return l - WALL_CENTER_CM;
    return 0.0f;
}

// Waits for a hand over the front sensor (3 readings under 5 cm), then for it to go away.
void waitForHandSignal() {
    Serial.println(F("Centre the robot in cell 1, then cover the front sensor with your hand and take it away."));
    int seen = 0;
    while (seen < 3) {
        seen = (readUltrasonic(PIN_ULTRA_FRONT_TRIG, PIN_ULTRA_FRONT_ECHO) < 5.0f) ? seen + 1 : 0;
        delay(60);
    }
    Serial.println(F("Hand seen - take it away."));
    elogStart();   // run log in EEPROM (only in firmware that called elogEnable())
    while (readUltrasonic(PIN_ULTRA_FRONT_TRIG, PIN_ULTRA_FRONT_ECHO) < 10.0f) delay(60);
    Serial.println(F("Starting in 3 s. Keep clear and do not touch the robot."));
    delay(3000);
}
