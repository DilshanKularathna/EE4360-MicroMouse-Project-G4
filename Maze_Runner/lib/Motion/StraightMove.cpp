#include "StraightMove.h"
#include <util/atomic.h>
#include "globals.h"
#include "Gyro.h"
#include "MotorDriver.h"
#include "Ultrasonic.h"
#include "LineFollower.h"
#include "WhiteCell.h"
#include "Sensing.h"
#include "Turns.h"
#include "HeadingFix.h"

DriveOptions driveOpt;

// Straight-move tuning row in use (config.h). useSpeed() switches it.
// The three gains are copied into variables so the autotune can change them.
const SpeedProfile *activeSpeed = &SPEED_EXPLORE;
float wallYawGain = SPEED_EXPLORE.wallYawGain;
float maxWallYaw  = SPEED_EXPLORE.maxWallYaw;
float headingKp   = SPEED_EXPLORE.headingKp;

void useSpeed(const SpeedProfile &p) {
    activeSpeed = &p;
    wallYawGain = p.wallYawGain;
    maxWallYaw  = p.maxWallYaw;
    headingKp   = p.headingKp;
}

long  lastMoveL = 0, lastMoveR = 0;
bool  lastMoveOk      = true;
bool  lastMoveTimedOut = false;
float lastMoveYawDev   = 0.0f;
float mazeOdoCm       = 0.0f;
bool  lineModePending = false;

float statSumErr2 = 0.0f;
float statSumYaw2 = 0.0f;
int   statN       = 0;
int   statClose   = 0;

static const long TARGET_TICKS_FWD = (long)TICKS_PER_CELL_25CM;

// Distance PID state
static float eprevL = 0, eintegralL = 0;
static float eprevR = 0, eintegralR = 0;
static long  prevT  = 0;

void moveForwardPID() { moveForwardCells(1); }

// Drives `cells` cells in one continuous move (no stop at each cell centre), with the
// straight-move tuning row in use (activeSpeed, see useSpeed()).
void moveForwardCells(uint8_t cells) {
    if (cells < 1) cells = 1;
    const float maxDuty  = activeSpeed->topDuty;
    const float rampMs   = activeSpeed->rampMs;
    const float decelCm  = activeSpeed->decelCm;
    const float steerLim = activeSpeed->steerMax;
    if (gyroReady()) gyroCheck();   // sensor reset by a supply dip? wake it before the move
    resetEncoders();
    if (driveOpt.whiteCheck) whiteMoveReset();
    headingFixClear();

    long targetL = TARGET_TICKS_FWD * cells;
    long targetR = TARGET_TICKS_FWD * cells;

    eprevL     = 0;
    eintegralL = 0;
    eprevR     = 0;
    eintegralR = 0;
    prevT      = micros();

    bool          reached            = false;
    unsigned long startTime          = millis();
    unsigned long lastCheck          = 0;
    float         steeringAdjustment = 0;   // positive = turn left
    float         desiredYaw         = headingRef;   // heading target (deg, right = positive)

    // Last 3 side readings, started from the readings taken before the move
    float lBuf[3] = {max(leftDist, 0.0f),  max(leftDist, 0.0f),  max(leftDist, 0.0f)};
    float rBuf[3] = {max(rightDist, 0.0f), max(rightDist, 0.0f), max(rightDist, 0.0f)};
    int   sensorTurn = 0;   // 0 = front, 1 = left, 2 = right
    bool  wallLPrev  = lBuf[2] < WALL_THRESHOLD;
    bool  wallRPrev  = rBuf[2] < WALL_THRESHOLD;
    bool  edgeDone   = false;
    unsigned long lastIrCheck = 0;
    unsigned long lastWhiteCheck = 0;

    // Front wall: where the move must end (encoder average), from the front sensor
    bool    wallLimit  = false;
    long    wallStop   = 0;
    float   prevWallAt = -100.0f;   // last wall position, cm from the move start
    uint8_t clearReads = 0;

    while (!reached) {
        if (millis() - startTime > 2500UL + 1500UL * cells)
            break;

        // One sensor every 25 ms, in turn, so one sensor cannot hear another's echo
        if (millis() - lastCheck >= 25) {
            lastCheck  = millis();
            sensorTurn = (sensorTurn + 1) % 3;

            if (sensorTurn == 0) {
                float f = readUltrasonic(PIN_ULTRA_FRONT_TRIG, PIN_ULTRA_FRONT_ECHO);
                // Too close: stop at once. With the slow-down running this happens only at the
                // target itself; without it, FRONT_SLOW_CM earlier.
                float hardStop = wallLimit ? FRONT_TARGET_CM : FRONT_TARGET_CM + FRONT_SLOW_CM;
                if (f > 0.1f && f <= hardStop) {
                    Serial.println(F("Front wall - stop, align slowly"));
                    reached = true;
                    stopMotors();
                    break;
                }
                if (f > 0.1f && f <= FRONT_TARGET_CM + FRONT_BRAKE_CM) {
                    float wallAt = encAvg() / TICKS_PER_CM + f;
                    if (fabs(wallAt - prevWallAt) <= FRONT_CONFIRM_CM) {   // two readings agree
                        long stopAt = (long)((wallAt - FRONT_TARGET_CM) * TICKS_PER_CM);
                        long encStop = (targetL + targetR) / 2;
                        if (stopAt < encStop && (!wallLimit || wallStop >= encStop)) {   // report once
                            Serial.print(F("Front wall ahead - slowing, stop at cm="));
                            Serial.println(stopAt / TICKS_PER_CM, 1);
                        }
                        wallStop  = stopAt;
                        wallLimit = true;
                    }
                    prevWallAt = wallAt;
                    clearReads = 0;
                } else {
                    prevWallAt = -100.0f;
                    if (clearReads < 2 && ++clearReads == 2) wallLimit = false;   // it was not a wall
                }
            } else {
                float  d   = (sensorTurn == 1) ? readUltrasonic(PIN_ULTRA_LEFT_TRIG, PIN_ULTRA_LEFT_ECHO)
                                               : readUltrasonic(PIN_ULTRA_RIGHT_TRIG, PIN_ULTRA_RIGHT_ECHO);
                float *buf = (sensorTurn == 1) ? lBuf : rBuf;
                if (d >= 0.0f) {   // negative = bad echo: skip it
                    buf[0] = buf[1];
                    buf[1] = buf[2];
                    buf[2] = d;
                }

                float l = median3(lBuf);
                float r = median3(rBuf);

                headingFixWallSample(sensorTurn, d, l, r);

                // A side wall starting or ending marks the cell boundary (logged for calibration).
                // With EDGE_CORRECTION the move is re-aimed to stop on the next cell centre.
                bool wallLNow = l < WALL_THRESHOLD;
                bool wallRNow = r < WALL_THRESHOLD;
                bool flipL    = wallLNow != wallLPrev;
                if (flipL || wallRNow != wallRPrev) {
                    long lp, rp;
                    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                        lp = leftEncoderCount;
                        rp = rightEncoderCount;
                    }
                    float doneCm  = (lp + rp) / 2.0f / TICKS_PER_CM;
                    bool  nowWall = flipL ? wallLNow : wallRNow;

                    if (driveOpt.logMove) {
                        Serial.print(F("edge "));
                        Serial.print(flipL ? 'L' : 'R');
                        Serial.print(nowWall ? F(" open->wall at ") : F(" wall->open at "));
                        Serial.print(doneCm, 1);
                        Serial.println(F(" cm (geometry: 7.2)"));
                    }

                    if (EDGE_CORRECTION && !edgeDone && doneCm > 2.0f && doneCm < 15.0f) {
                        long remaining = (long)(EDGE_TO_CENTER_CM * TICKS_PER_CM);
                        targetL  = lp + remaining;
                        targetR  = rp + remaining;
                        edgeDone = true;
                    }
                }
                wallLPrev = wallLNow;
                wallRPrev = wallRNow;

                headingFixHoldSample(sensorTurn, l, r);

                float wallErr = wallError(l, r);
                if (driveOpt.steerWalls && gyroReady()) {  // the walls only nudge the heading target
                    float yawOff = -wallYawGain * wallErr;
                    // Nearly touching: extra push away (both 9x9 stops on 2026-11-30 began with
                    // the robot at 0-1 cm from the right wall, where the normal push was ~3 deg)
                    if (l < CLOSE_WALL_CM) yawOff += CLOSE_WALL_GAIN * (CLOSE_WALL_CM - max(l, 0.0f));
                    if (r < CLOSE_WALL_CM) yawOff -= CLOSE_WALL_GAIN * (CLOSE_WALL_CM - max(r, 0.0f));
                    desiredYaw = headingRef + constrain(yawOff, -maxWallYaw, maxWallYaw);
                }

                if (sensorTurn == 2 && (l < WALL_THRESHOLD || r < WALL_THRESHOLD)) {
                    float yawDev = gyroYaw() - headingRef;
                    statSumErr2 += wallErr * wallErr;
                    statSumYaw2 += yawDev * yawDev;
                    statN++;
                    if (l < 1.0f || r < 1.0f) statClose++;
                }
                else if (driveOpt.steerWalls)
                    steeringAdjustment = constrain(WALL_STEER_GAIN * wallErr, -steerLim, steerLim);

                if (driveOpt.logMove == 1 && sensorTurn == 2) {          // text, for the log file
                    long lp, rp;
                    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                        lp = leftEncoderCount;
                        rp = rightEncoderCount;
                    }
                    Serial.print(F("mv cm=")); Serial.print((lp + rp) / 2.0f / TICKS_PER_CM, 1);
                    Serial.print(F(" LR="));   Serial.print(lp - rp);
                    Serial.print(F(" st="));   Serial.print(steeringAdjustment, 1);
                    Serial.print(F(" L="));    Serial.print(l, 1);
                    Serial.print(F(" R="));   Serial.print(r, 1);
                    Serial.print(F(" werr="));   Serial.print(wallErr, 1);
                    Serial.print(F(" desYaw=")); Serial.print(desiredYaw - headingRef, 1);
                    Serial.print(F(" yaw="));    Serial.println(gyroYaw() - headingRef, 1);
                }
                if (driveOpt.logMove == 2 && sensorTurn == 2) {          // Teleplot graph lines
                    Serial.print(F(">L:"));      Serial.println(l, 1);
                    Serial.print(F(">R:"));      Serial.println(r, 1);
                    Serial.print(F(">werr:"));   Serial.println(wallErr, 1);
                    Serial.print(F(">desYaw:")); Serial.println(desiredYaw - headingRef, 1);
                    Serial.print(F(">yaw:"));    Serial.println(gyroYaw() - headingRef, 1);
                }
            }
        }

        if (gyroReady()) {   // the gyro holds that heading on every loop
            gyroUpdate();    // always, so the heading stays right for the next turn and the log
            if (driveOpt.steerGyro)
                steeringAdjustment = constrain(headingKp * (gyroYaw() - desiredYaw) + activeSpeed->headingKd * gyroRate(),
                                               -steerLim, steerLim);
        }
        /// Teleplot graph lines for the gyro tuning stage (stage 3 = gyro only)
        static unsigned long lastHeadingPlotMs = 0;
        const unsigned long nowMs = millis();

        if (driveOpt.plotHeading && gyroReady() && nowMs - lastHeadingPlotMs >= 25) {
            lastHeadingPlotMs = nowMs;
            Serial.print(F(">target_deg:"));
            Serial.println(desiredYaw, 2);
            Serial.print(F(">yaw_deg:"));
            Serial.println(gyroYaw(), 2);
            Serial.print(F(">steering_pct:"));
            Serial.println(steeringAdjustment, 2);
        }

        long  currT  = micros();
        float deltaT = (currT - prevT) / 1e6f;
        prevT        = currT;
        if (deltaT <= 0)
            deltaT = 1e-3f;

        long leftPos, rightPos;
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
            leftPos  = leftEncoderCount;
            rightPos = rightEncoderCount;
        }

        if (driveOpt.whiteCheck && micros() - lastWhiteCheck >= 5000) {   // white floor check every 5 ms
            lastWhiteCheck = micros();
            whiteMoveUpdate((leftPos + rightPos) / 2.0f / TICKS_PER_CM);
        }

        if (driveOpt.lineMarker && micros() - lastIrCheck >= 3000) {   // marker check every 3 ms
            lastIrCheck = micros();
            if (markerUpdate(mazeOdoCm + (leftPos + rightPos) / 2.0f / TICKS_PER_CM) == MARKER_FOUND &&
                driveOpt.markerStop) {
                Serial.println(F("Special cell found - stopping the move"));
                lineModePending = true;
                reached = true;
                stopMotors();
                break;
            }
        }

        if (driveOpt.steerEnc) {
            // Left wheel ahead = robot turning right -> positive = steer left
            steeringAdjustment = constrain(ENC_SYNC_KP * (float)(leftPos - rightPos), -5.0f, 5.0f);
        }

        // Distance uses the AVERAGE of both wheels. With a separate target per wheel, the wheel
        // that got ahead (because of steering) stopped first and the other one caught up,
        // spinning the robot at the end of every move and undoing the steering.
        float eAvg  = ((float)(targetL + targetR) - (float)(leftPos + rightPos)) / 2.0f;
        if (wallLimit) {   // a wall nearer than the encoder target: end the move there (no reversing)
            float eWall = (float)wallStop - (leftPos + rightPos) / 2.0f;
            if (eWall < eAvg) eAvg = max(eWall, 0.0f);
        }
        float eL    = eAvg;
        float dedtL = (eL - eprevL) / deltaT;
        eintegralL += eL * deltaT;
        float uL = MOVE_KP_L * eL + MOVE_KD_L * dedtL + MOVE_KI_L * eintegralL;

        float eR    = eAvg;
        float dedtR = (eR - eprevR) / deltaT;
        eintegralR += eR * deltaT;
        float uR = MOVE_KP_R * eR + MOVE_KD_R * dedtR + MOVE_KI_R * eintegralR;

        float pwrL = fabs(uL);
        float pwrR = fabs(uR);

        if (pwrL > maxDuty)
            pwrL = maxDuty;
        if (pwrR > maxDuty)
            pwrR = maxDuty;

        float steer = steeringAdjustment;
#if MOVE_PROFILE
        // Speed profile. Without it the duty jumped 0 -> top duty in one loop (kick at the start)
        // and stayed at top duty until ~0.2 cm from the target (kp saturates), then the robot
        // slammed to a stop while the +-5 steering pivoted it on one wheel (kick at the end).
        float rampCap  = MOVE_START_DUTY + (maxDuty - MOVE_START_DUTY) *
                         (float)(millis() - startTime) / rampMs;
        float remCm    = fabs(eAvg) / TICKS_PER_CM;
        float decelCap = MOVE_END_DUTY + (maxDuty - MOVE_END_DUTY) * remCm / decelCm;
        float cap      = min(rampCap, decelCap);
        if (pwrL > cap) pwrL = cap;
        if (pwrR > cap) pwrR = cap;
        // Feedforward for the left/right motor mismatch, which changes with duty: at top duty
        // the robot drifts right (needs + steering), near MOVE_END_DUTY it swings left
        // (left deadband 16 vs right 13). Teleplot 2026-11-30: steering +1 cruising, -2..-3 at the stop.
        float base = min(pwrL, pwrR);
        float k    = constrain((base - MOVE_END_DUTY) / (maxDuty - MOVE_END_DUTY), 0.0f, 1.0f);
        steer += activeSpeed->ffLow + (activeSpeed->ffHigh - activeSpeed->ffLow) * k;
        // Steering in proportion to the duty: a fixed +-5 on a near-zero duty is a pivot turn
        float steerMax = MOVE_STEER_FRAC * base;
        steer = constrain(steer, -steerMax, steerMax);
#endif

        // When a wheel runs backwards (overshoot), the steering has to be flipped for it,
        // otherwise it turns the robot the wrong way
        pwrL -= (uL > 0) ? steer : -steer;
        pwrR += (uR > 0) ? steer : -steer;

        if (pwrL > maxDuty + 5)
            pwrL = maxDuty + 5;
        if (pwrL < 0)
            pwrL = 0;
        if (pwrR > maxDuty + 5)
            pwrR = maxDuty + 5;
        if (pwrR < 0)
            pwrR = 0;

        if (pwrL > 0 && pwrL < MIN_DUTY_LEFT)  pwrL = MIN_DUTY_LEFT;
        if (pwrR > 0 && pwrR < MIN_DUTY_RIGHT) pwrR = MIN_DUTY_RIGHT;

        int dirL = (uL > 0) ? 1 : -1;
        int dirR = (uR > 0) ? 1 : -1;

        if (abs(eL) < 5 && abs(eR) < 5) {
            reached = true;
            stopMotors();
        } else {
            setMotors(dirL * pwrL, dirR * pwrR);
        }

        eprevL = eL;
        eprevR = eR;
    }
    stopMotors();

    unsigned long t = millis();
    while (millis() - t < 200)              // let it settle; keep the gyro running to catch coasting
        if (gyroReady()) gyroUpdate();

    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        lastMoveL = leftEncoderCount;
        lastMoveR = rightEncoderCount;
    }
    mazeOdoCm += (lastMoveL + lastMoveR) / 2.0f / TICKS_PER_CM;
    if (driveOpt.logMove) {
        Serial.print(F("move done: L="));  Serial.print(lastMoveL);
        Serial.print(F(" R="));            Serial.print(lastMoveR);
        Serial.print(F(" LR="));           Serial.print(lastMoveL - lastMoveR);
        Serial.print(F(" gyro="));         Serial.print(gyroYaw() - headingRef, 1);
        Serial.print(F(" ms="));           Serial.print(millis() - startTime);
        Serial.println(reached ? F("") : F(" (TIMEOUT)"));
    }
    lastMoveTimedOut = !reached;
    lastMoveYawDev   = gyroReady() ? gyroYaw() - headingRef : 0.0f;
    lastMoveOk = reached && (!gyroReady() || fabs(lastMoveYawDev) < MOVE_MAX_YAW_DEV);
    headingFixAfterMove(lastMoveOk);
}
