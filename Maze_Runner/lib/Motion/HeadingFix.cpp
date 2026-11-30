#include "HeadingFix.h"
#include <util/atomic.h>
#include "config.h"
#include "globals.h"
#include "Gyro.h"
#include "Sensing.h"
#include "StraightMove.h"
#include "Turns.h"

float headingFixTotal = 0.0f;

// ---- Heading from the side walls ----
// During a move, side distance is fitted against distance driven (least squares). The slope
// gives the robot's real angle to that wall; comparing it with what the gyro said at the same
// moments gives the gyro's heading error, which is then taken out of headingRef.
struct WallFit {
    uint8_t n;
    float   sx, sy, sxx, sxy, sg, x0, x1;
    void clear() { n = 0; sx = sy = sxx = sxy = sg = 0.0f; }
    void add(float x, float y, float g) {
        if (n == 0) x0 = x;
        x1 = x;
        n++;
        sx += x; sy += y; sxx += x * x; sxy += x * y; sg += g;
    }
    // slopeDeg = angle of the wall line (distance growing = +), gyroAvg = mean gyro deviation
    bool result(float &slopeDeg, float &gyroAvg) const {
        if (n < WALL_FIT_MIN_SAMPLES || x1 - x0 < WALL_FIT_MIN_SPAN_CM) return false;
        float den = n * sxx - sx * sx;
        if (den <= 0.0f) return false;
        slopeDeg = atan((n * sxy - sx * sy) / den) * 57.2958f;
        gyroAvg  = sg / n;
        return fabs(slopeDeg) <= WALL_FIT_MAX_ANGLE;
    }
};
static WallFit fitL, fitR;

// ---- Heading from the centring offset ----
// With walls on both sides, the centring shifts the heading target to pull the robot back to
// the middle. If the gyro's "straight" is off by a few degrees, the robot settles off centre
// and holds that angle for the whole corridor (run 2026-11-30: L=1.0 R=4.9 for whole moves
// at gyro +6; the next open stretch then steered it into a post). The average gyro angle held
// between two walls is that offset, so after the move headingRef moves part of the way to it.
// This is an integral term on the wall error.
// 9x9 runs 2026-11-30: both-wall samples alone came too rarely (5 fixes in 25 moves) and
// 2 deg per move was too slow; the robot hugged the right wall. One-wall moves gave the same
// sign and size (-1.5 to -3.6 deg in the same stretch), so they are used too.
//
// The average gyro angle alone is only the offset when the robot is NOT moving sideways.
// While it recovers from an off-centre start it yaws toward the middle on purpose, and that
// angle was learned as gyro error (tune4 2026-11-30: started 2.7 cm right, avg yaw -6.3 ->
// ref -3.0 deg). So the wall error is also fitted against distance: its slope is the robot's
// real angle to the corridor, and offset = avg gyro angle - real angle.
struct HoldAcc {
    uint8_t n;
    float   sg, sx, sxx, sw, sxw;   // sums: gyro, distance, distance^2, wall error, dist*werr
    void clear() { n = 0; sg = sx = sxx = sw = sxw = 0.0f; }
    void add(float x, float w, float g) {
        n++; sg += g; sx += x; sxx += x * x; sw += w; sxw += x * w;
    }
    // werrPerCm: wall error change per cm sideways (2 with both walls, 1 with one wall)
    bool offset(float werrPerCm, float &gAvg, float &realDeg) const {
        if (n < HOLD_MIN_SAMPLES) return false;
        float xVar = sxx / n - (sx / n) * (sx / n);
        if (xVar < HOLD_MIN_XVAR) return false;
        float slope = (sxw / n - (sx / n) * (sw / n)) / xVar;   // werr per cm driven
        gAvg    = sg / n;
        realDeg = constrain(atan(slope / werrPerCm) * 57.2958f, -15.0f, 15.0f);  // right = +
        return true;
    }
};
static HoldAcc holdBoth, holdOne;

static float movedCm() {
    long lp, rp;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        lp = leftEncoderCount;
        rp = rightEncoderCount;
    }
    return (lp + rp) / 2.0f / TICKS_PER_CM;
}

void headingFixClear() {
    fitL.clear();
    fitR.clear();
    holdBoth.clear();
    holdOne.clear();
}

// Samples for the wall-angle fit: only real wall readings (under 1 cm the
// sensor is too close to measure and just reads ~0).
void headingFixWallSample(int sensorTurn, float d, float l, float r) {
    if (driveOpt.headingFromWalls && gyroReady() && d >= 0.0f) {
        float x = movedCm();
        float g = gyroYaw() - headingRef;
        if (x > 2.0f) {
            if (sensorTurn == 1 && l > 1.0f && l < WALL_THRESHOLD) fitL.add(x, l, g);
            if (sensorTurn == 2 && r > 1.0f && r < WALL_THRESHOLD) fitR.add(x, r, g);
        }
    }
}

// Heading held along the walls (applyHoldFix after the move)
void headingFixHoldSample(int sensorTurn, float l, float r) {
    if (driveOpt.holdFix && sensorTurn == 2 && gyroReady() &&
        fabs(gyroRate()) < HOLD_MAX_RATE) {
        bool  inL = l < WALL_THRESHOLD, inR = r < WALL_THRESHOLD;
        bool  bothOk = inL && inR && l > 1.0f && r > 1.0f && l + r > HOLD_WIDTH_MIN && l + r < HOLD_WIDTH_MAX;
        bool  oneOk  = inL != inR && (inL ? l : r) > HOLD_ONE_MIN_CM;
        float x = movedCm();
        if ((bothOk || oneOk) && x > HOLD_START_CM) {
            float g = gyroYaw() - headingRef;
            float w = wallError(l, r);   // l - r, or the one-wall form
            if (bothOk) holdBoth.add(x, w, g);
            else        holdOne.add(x, w, g);
        }
    }
}

// Called after a move. true = a correction was made (the wall fit is then skipped).
// Both-wall samples are used if there are enough, otherwise one-wall samples.
static bool applyHoldFix() {
    if (!driveOpt.holdFix) return false;
    float gAvg, realDeg;
    bool  both = holdBoth.offset(2.0f, gAvg, realDeg);
    if (!both && !holdOne.offset(1.0f, gAvg, realDeg)) return false;
    float err = gAvg - realDeg;   // what the gyro calls straight vs the corridor
    float fix = constrain(HOLD_GAIN * err, -HOLD_MAX_FIX, HOLD_MAX_FIX);
    headingRef += fix;
    headingFixTotal += fix;
    if (driveOpt.logMove) {
        Serial.print(F("hdg hold: avg yaw="));   Serial.print(gAvg, 1);
        Serial.print(F(" real="));               Serial.print(realDeg, 1);
        Serial.print(both ? F(" (both walls) n=") : F(" (one wall) n="));
        Serial.print(both ? holdBoth.n : holdOne.n);
        Serial.print(F(" -> ref "));             Serial.print(fix >= 0 ? '+' : '-');
        Serial.print(fabs(fix), 1);              Serial.print(F(" deg (total "));
        Serial.print(headingFixTotal, 1);        Serial.println(F(")"));
    }
    return true;
}

// Called after a move: corrects headingRef so that "straight" matches the walls again.
static void applyWallHeadingFix() {
    float sL, gL, sR, gR;
    bool  okL = fitL.result(sL, gL);   // left distance growing = robot angled right
    bool  okR = fitR.result(sR, gR);   // right distance growing = robot angled left
    if (!okL && !okR) return;

    float errL = okL ? gL - sL : 0.0f;    // gyro said minus what the wall says
    float errR = okR ? gR + sR : 0.0f;
    float err;
    if (WALL_FIT_BOTH_ONLY && !(okL && okR)) return;   // one wall alone was too noisy
    if (okL && okR) {
        if (fabs(errL - errR) > WALL_FIT_AGREE_DEG) {
            if (driveOpt.logMove) {
                Serial.print(F("hdg fix skipped: walls disagree L=")); Serial.print(errL, 1);
                Serial.print(F(" R="));                               Serial.println(errR, 1);
            }
            return;
        }
        err = (errL + errR) / 2.0f;
    } else {
        err = okL ? errL : errR;
    }
    float fix = constrain(WALL_FIT_GAIN * err, -WALL_FIT_MAX_FIX, WALL_FIT_MAX_FIX);
    headingRef += fix;
    headingFixTotal += fix;
    if (driveOpt.logMove) {
        Serial.print(F("hdg fix: gyro error="));  Serial.print(err, 1);
        Serial.print(okL && okR ? F(" (both walls)") : (okL ? F(" (left wall)") : F(" (right wall)")));
        Serial.print(F(" -> ref "));              Serial.print(fix >= 0 ? '+' : '-');
        Serial.print(fabs(fix), 1);               Serial.println(F(" deg"));
    }
}

void headingFixAfterMove(bool moveOk) {
    if (gyroReady() && moveOk && !applyHoldFix() && driveOpt.headingFromWalls) applyWallHeadingFix();
}
