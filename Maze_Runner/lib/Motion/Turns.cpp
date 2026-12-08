#include "Turns.h"
#include <util/atomic.h>
#include "globals.h"
#include "Gyro.h"
#include "MotorDriver.h"
#include "Ultrasonic.h"
#include "LineFollower.h"
#include "Sensing.h"
#include "StraightMove.h"
#include "EventLog.h"

float headingRef = 0.0f;

// Drives slowly forward/back until the front reading equals target.
// FRONT_TARGET_CM keeps a small safety gap; FRONT_CENTER_CM puts the axle exactly on the centre.
void alignToFrontWall(float target) {
    unsigned long start = millis();
    while (millis() - start < 1500) {
        float f = readUltrasonic(PIN_ULTRA_FRONT_TRIG, PIN_ULTRA_FRONT_ECHO);
        if (f > FRONT_WALL_CM) break;                 // no wall ahead after all
        float err = f - target;                       // > 0: too far from the wall
        if (fabs(err) <= 0.4f) break;
        int duty = (err > 0) ? FRONT_ALIGN_DUTY : -FRONT_ALIGN_DUTY;
        setMotors(duty, duty);
        gyroWait(30);
    }
    stopMotors();
    gyroWait(100);
}

// Turns so the heading lands on an exact multiple of 90 degrees (no drift build-up).
void turnBy(float delta) {
    if (driveOpt.lineMarker) markerReset();   // a new direction: start the pattern again
    currentHeading = (currentHeading + 4 + (int)(delta / 90.0f)) % 4;
    if (!gyroReady()) {
        turnDegrees(delta);
        return;
    }
    gyroCheck();                          // sensor reset by a supply dip? wake it first
    gyroUpdate();
    // Before the turn the robot points at headingRef within a few degrees. A much larger error
    // means the yaw itself is wrong (bad readings): turning by it would spin the robot round
    // and round. Trust the map heading instead and turn by the plain angle.
    float off = gyroYaw() - headingRef;
    if (fabs(off) > HEADING_JUMP_MAX_DEG) {
        Serial.print(F("  GYRO: yaw ")); Serial.print(off, 0);
        Serial.println(F(" deg off the heading before a turn - yaw wrong, reset to the heading"));
        elog.print(F("GYRO yaw off ")); elog.print((int)off); elog.println(F(" deg before a turn - reset"));
        gyroShiftYaw(-off);
    }
    headingRef += delta;
    TurnResult r = turnDegreesWith(headingRef - gyroYaw(), TURN_KP, TURN_MIN_DUTY, TURN_SPEED);
    if (r.gyroFailed || r.timedOut || fabs(r.finalError) > 8.0f) {
        Serial.print(F("  TURN ")); Serial.print((int)delta);
        Serial.print(r.gyroFailed ? F(": GYRO FAILED - finished on the encoders") :
                     r.timedOut   ? F(": TIMED OUT, error ") : F(": error "));
        if (!r.gyroFailed) Serial.print(r.finalError, 1);
        Serial.print(F(" (gyro resets ")); Serial.print(gyroResets());
        Serial.print(F(", bad reads ")); Serial.print(gyroReadErrors()); Serial.println(')');
        elog.print(F("turn ")); elog.print((int)delta);
        elog.print(r.gyroFailed ? F(" GYRO FAIL") : r.timedOut ? F(" TIMEOUT err ") : F(" err "));
        if (!r.gyroFailed) elog.print((int)r.finalError);
        elog.print(F(" ms ")); elog.print(r.timeMs);
        elog.print(F(" gr ")); elog.print(gyroResets()); elog.print('/'); elog.println(gyroReadErrors());
    }
}

long encAvg() {
    long l, r;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        l = leftEncoderCount;
        r = rightEncoderCount;
    }
    return (l + r) / 2;
}

// Short straight move at low speed, holding the gyro heading. cm < 0 = backwards.
void driveStraightCm(float cm) {
    resetEncoders();
    long          target = (long)(fabs(cm) * TICKS_PER_CM);
    int           sign   = (cm < 0) ? -1 : 1;
    unsigned long start  = millis();
    while (labs(encAvg()) < target && millis() - start < 2500) {
        float st = 0.0f;   // > 0 = turn left (same convention as moveForwardPID)
        if (gyroReady()) {
            gyroUpdate();
            st = constrain(headingKp * (gyroYaw() - headingRef), -5.0f, 5.0f);
        }
        if (sign < 0) st = -st;   // backwards: the same wheel difference turns the other way
        setMotors(sign * (FRONT_ALIGN_DUTY - st), sign * (FRONT_ALIGN_DUTY + st));
    }
    stopMotors();
    gyroWait(200);
}

// Backs slowly until both wheels stop (robot flat against the wall behind it).
// Returns false if no wall was met within BUMP_MAX_CM. cm = distance backed.
bool backIntoWall(float &cm) {
    resetEncoders();
    setMotors(-BUMP_DUTY, -BUMP_DUTY);
    unsigned long start = millis(), lastCheck = millis();
    long          prevL = 0, prevR = 0;
    uint8_t       still = 0;
    bool          found = false;
    while (millis() - start < 3000) {
        if (gyroReady()) gyroUpdate();
        if (millis() - lastCheck < 50) continue;
        lastCheck = millis();
        long l, r;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            l = leftEncoderCount;
            r = rightEncoderCount;
        }
        cm = -(l + r) / 2.0f / TICKS_PER_CM;
        if (cm > BUMP_MAX_CM) break;                       // nothing behind
        bool moving = labs(l - prevL) > 2 || labs(r - prevR) > 2;
        prevL = l;
        prevR = r;
        if (millis() - start < 300 || moving) { still = 0; continue; }   // still starting / moving
        if (++still >= 3) { found = true; break; }        // both wheels stopped for 150 ms
    }
    stopMotors();
    gyroWait(300);
    return found;
}
