#include <Wire.h>
#include "config.h"
#include "Gyro.h"

static const uint8_t MPU_ADDR       = 0x68;
static const float   LSB_PER_DEG_S  = 32.8f;    // range +-1000 deg/s

static float biasZ = 0.0f;   // deg/s
static float yaw   = 0.0f;   // deg
static float rate  = 0.0f;   // deg/s
static unsigned long lastUs = 0;
static bool ready = false;
static int16_t  lastRaw    = 0;
static uint16_t readErrors = 0;   // I2C reads that failed or gave an impossible rate
static uint16_t resetCount = 0;   // times the sensor was found asleep/reset and woken again

static void writeReg(uint8_t reg, uint8_t val) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    Wire.write(val);
    Wire.endTransmission();
}

static bool readReg(uint8_t reg, uint8_t &val) {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(reg);
    if (Wire.endTransmission(false) != 0) return false;
    if (Wire.requestFrom(MPU_ADDR, (uint8_t)1) != 1) return false;
    val = Wire.read();
    return true;
}

// A failed read (I2C error or timeout, e.g. a supply dip) keeps the last good value instead
// of using garbage (2026-12-07: robot spun on the spot - a bad yaw never reaches the target).
static int16_t readGyroZRaw() {
    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x47);
    if (Wire.endTransmission(false) != 0 || Wire.requestFrom(MPU_ADDR, (uint8_t)2) != 2) {
        readErrors++;
        return lastRaw;
    }
    uint8_t hi = Wire.read();
    uint8_t lo = Wire.read();
    lastRaw = (int16_t)((hi << 8) | lo);
    return lastRaw;
}

static void setupSensor() {
    writeReg(0x6B, 0x00);                   // wake up
    writeReg(0x1B, 0x10);                   // gyro range +-1000 deg/s (turns exceed 250)
}

bool gyroBegin() {
    Wire.begin();
    Wire.setClock(400000);
    Wire.setWireTimeout(3000, true);        // a stuck I2C bus must not hang the robot with the motors on

    Wire.beginTransmission(MPU_ADDR);
    Wire.write(0x75);                       // WHO_AM_I
    Wire.endTransmission(false);
    Wire.requestFrom(MPU_ADDR, (uint8_t)1);
    if (Wire.read() != 0x68) return false;

    setupSensor();
    delay(100);
    ready = true;
    return true;
}

bool gyroReady() { return ready; }

bool gyroCalibrate(int samples) {
    long sum = 0;
    int16_t minV = 32767;
    int16_t maxV = -32768;

    for (int i = 0; i < samples; i++) {
        int16_t v = readGyroZRaw();
        sum += v;
        if (v < minV) minV = v;
        if (v > maxV) maxV = v;
        delay(2);
    }

    lastUs = micros();   // yaw is kept: only the bias is refreshed
    if ((maxV - minV) / LSB_PER_DEG_S >= 3.0f) return false;   // robot moved: keep old bias

    biasZ = (sum / (float)samples) / LSB_PER_DEG_S;
    return true;
}

void gyroUpdate() {
    unsigned long now = micros();
    float dt = (now - lastUs) / 1e6f;
    lastUs = now;

    float r = -(readGyroZRaw() / LSB_PER_DEG_S - biasZ) * GYRO_SCALE;   // sensor is mounted reversed
    if (fabs(r) > GYRO_MAX_RATE) {          // the robot never turns this fast: a bad reading
        readErrors++;
        r = rate;
    }
    rate = r;
    yaw += rate * dt;
}

// The MPU-6050 wakes up asleep (all zero readings) and at +-250 deg/s after a supply dip.
// Checks that it is still awake at +-1000 deg/s; if not (or it does not answer) sets it up again.
// true = it was fine.
bool gyroCheck() {
    if (!ready) return false;
    uint8_t pwr = 0xFF, range = 0xFF;
    bool ok = readReg(0x6B, pwr) && readReg(0x1B, range) && pwr == 0x00 && (range & 0x18) == 0x10;
    if (!ok) {
        resetCount++;
        setupSensor();
        delay(30);                          // first samples after wake-up
        lastUs = micros();
    }
    return ok;
}

uint16_t gyroReadErrors() { return readErrors; }
uint16_t gyroResets()     { return resetCount; }

float gyroYaw()  { return yaw; }
float gyroRate() { return rate; }

void gyroShiftYaw(float delta) { yaw += delta; }

void gyroResetYaw() {
    yaw    = 0.0f;
    lastUs = micros();
}
