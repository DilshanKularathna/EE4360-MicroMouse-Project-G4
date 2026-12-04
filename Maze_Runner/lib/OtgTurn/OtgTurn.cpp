#include "OtgTurn.h"
#include "config.h"      // CELL_SIZE_CM, WHEELBASE_CM, TICKS_PER_CM, FRONT_CENTER_CM, pins (read only)
#include "globals.h"     // leftEncoderCount / rightEncoderCount
#include "MotorDriver.h"
#include "Gyro.h"
#include "Ultrasonic.h"
#include "Sensing.h"     // median3, wallError
#include "OtgInternal.h"

enum { PH_CRUISE = 0, PH_TURN = 1, PH_EXIT = 2 };

// ---- sampled run, printed after the run (printing during it would stall the control loop) ----
#define OTG_SAMPLE_MS   25
// Ring buffer: when full, the oldest sample is overwritten, so the log always holds the LAST
// OTG_MAX_SAMPLES samples (the end of a run is where it fails). otgLogFinish() puts them back in
// time order; it is called before the samples are printed or saved.
static OtgSample samples[OTG_MAX_SAMPLES];
static uint16_t  sampleN    = 0;
static uint16_t  sampleHead = 0;   // full buffer: index of the oldest sample (0 = in time order)

static uint8_t pack10(float cm);

void otgLogReset() { sampleN = 0; sampleHead = 0; }
OtgSample *otgLogSamples() { return samples; }
uint16_t   otgLogCount()   { return sampleN; }
void       otgLogSetCount(uint16_t n) { sampleN = min(n, (uint16_t)OTG_MAX_SAMPLES); sampleHead = 0; }

static void reverseSamples(uint16_t a, uint16_t b) {   // reverse samples[a .. b-1]
    while (a + 1 < b) {
        OtgSample tmp = samples[a];
        samples[a++]  = samples[--b];
        samples[b]    = tmp;
    }
}

void otgLogFinish() {   // rotate in place (three reversals, no extra RAM)
    if (sampleHead == 0) return;
    reverseSamples(0, sampleHead);
    reverseSamples(sampleHead, sampleN);
    reverseSamples(0, sampleN);
    sampleHead = 0;
}

void otgLogAdd(unsigned long t, float d, float yaw, float rate, uint8_t phase, uint8_t leg,
               float vL, float vR, float sideL, float sideR, float front) {
    OtgSample *sp;
    if (sampleN < OTG_MAX_SAMPLES) {
        sp = &samples[sampleN++];
    } else {
        sp = &samples[sampleHead];
        sampleHead = (sampleHead + 1) % OTG_MAX_SAMPLES;
    }
    OtgSample &s = *sp;
    s.t     = (uint16_t)t;
    s.d10   = (int16_t)(d * 10.0f);
    s.yaw10 = (int16_t)(yaw * 10.0f);
    s.rate  = (int16_t)rate;
    s.phase = (uint8_t)((leg << 2) | (phase & 3));
    s.vL    = (uint8_t)constrain(vL, 0.0f, 255.0f);
    s.vR    = (uint8_t)constrain(vR, 0.0f, 255.0f);
    s.sL10  = pack10(sideL);
    s.sR10  = pack10(sideR);
    s.front = (uint8_t)constrain(front, 0.0f, 255.0f);
}

OtgParams otgDefaultParams() {
    OtgParams p;
    p.cruiseDuty    = OTG_CRUISE_DUTY;
    p.outerDuty     = OTG_OUTER_DUTY;
    p.turnRadiusCm  = OTG_TURN_RADIUS_CM;
    p.pivotLeadCm   = OTG_PIVOT_LEAD_CM;
    p.endLeadS      = OTG_END_LEAD_S;
    p.exitStartDuty = OTG_EXIT_START_DUTY;
    p.exitRampMs    = OTG_EXIT_RAMP_MS;
    p.frontTrigger  = OTG_FRONT_TRIGGER;
    return p;
}

void otgPrintParams(const OtgParams &p) {
    Serial.print(F("OTG PARAMS cruise="));   Serial.print(p.cruiseDuty, 0);
    Serial.print(F(" outer="));              Serial.print(p.outerDuty, 0);
    Serial.print(F(" radius="));             Serial.print(p.turnRadiusCm, 2);
    Serial.print(F(" pivotLeadCm="));        Serial.print(p.pivotLeadCm, 1);
    Serial.print(F(" leadSkew="));           Serial.print(OTG_PIVOT_LEAD_SKEW_CM, 1);
    Serial.print(F(" yawComp="));            Serial.print(OTG_PIVOT_YAW_COMP, 2);
    Serial.print(F(" endLeadS="));           Serial.print(p.endLeadS, 2);
    Serial.print(F(" exitStart="));          Serial.print(p.exitStartDuty, 0);
    Serial.print(F(" exitRampMs="));         Serial.print(p.exitRampMs, 0);
    Serial.print(F(" frontTrigger="));       Serial.print(p.frontTrigger ? 1 : 0);
    Serial.print(F(" wallGain="));           Serial.print(OTG_WALL_YAW_GAIN, 1);
    Serial.print(F(" wallKi="));             Serial.print(OTG_WALL_YAW_KI, 2);
    Serial.print(F(" wallMax="));            Serial.print(OTG_WALL_YAW_MAX, 1);
    Serial.print(F(" closeCm="));            Serial.print(OTG_CLOSE_WALL_CM, 1);
    Serial.print(F(" closeGain="));          Serial.print(OTG_CLOSE_WALL_GAIN, 1);
    Serial.print(F(" headKp="));             Serial.print(OTG_HEAD_KP, 2);
    Serial.print(F(" headKd="));             Serial.print(OTG_HEAD_KD, 3);
    Serial.print(F(" ff="));                 Serial.println(OTG_FF_STEER, 1);
}

void otgReadCounts(long &l, long &r) {
    noInterrupts();
    l = leftEncoderCount;
    r = rightEncoderCount;
    interrupts();
}

static float encCm() {
    long l, r;
    otgReadCounts(l, r);
    return (labs(l) + labs(r)) * 0.5f / TICKS_PER_CM;
}

void otgPushReading(float *buf, float d) {
    if (d < 0.0f) return;   // bad echo
    buf[0] = buf[1];
    buf[1] = buf[2];
    buf[2] = d;
}

static uint8_t pack10(float cm) {
    return (uint8_t)constrain(cm * 10.0f, 0.0f, 255.0f);
}

// Heading offset (deg) from the side walls, same idea as StraightMove: + = turn right.
// A side reading above OTG_WALL_MAX_CM is not used: at the end of a wall the sensor sees the
// post or the far wall at an angle (7-11 cm), which looked like the robot being far off centre.
float otgWallYawOffset(float l, float r) {
    if (l > OTG_WALL_MAX_CM) l = 100.0f;
    if (r > OTG_WALL_MAX_CM) r = 100.0f;
    float off = -OTG_WALL_YAW_GAIN * wallError(l, r);
    if (l < OTG_CLOSE_WALL_CM) off += OTG_CLOSE_WALL_GAIN * (OTG_CLOSE_WALL_CM - max(l, 0.0f));
    if (r < OTG_CLOSE_WALL_CM) off -= OTG_CLOSE_WALL_GAIN * (OTG_CLOSE_WALL_CM - max(r, 0.0f));
    return constrain(off, -OTG_WALL_YAW_MAX, OTG_WALL_YAW_MAX);
}

// Slow heading correction from the side walls (the integral of the centring). The gyro's
// "straight" drifts over a long run (scale error on every turn): the robot then holds a heading a
// few degrees off the corridor and runs 1-2 cm off centre, which eats the 1.5 cm clearance at the
// next turn. bias is added to the heading target and kept across turns. OTG_WALL_YAW_KI = 0: off.
void otgWallBias(float &bias, float l, float r, float rate, float dt) {
    if (OTG_WALL_YAW_KI <= 0.0f || fabs(rate) > 20.0f) return;
    if (l > OTG_WALL_MAX_CM) l = 100.0f;
    if (r > OTG_WALL_MAX_CM) r = 100.0f;
    if (l >= WALL_THRESHOLD && r >= WALL_THRESHOLD) return;   // no wall to centre on
    bias -= OTG_WALL_YAW_KI * wallError(l, r) * dt;
    bias  = constrain(bias, -OTG_WALL_BIAS_MAX, OTG_WALL_BIAS_MAX);
}

OtgResult otgRun(int8_t dir, uint8_t approachCells, uint8_t exitCells, const OtgParams &p, float yaw0) {
    OtgResult res = {};
    res.pivotSource    = 'E';
    res.pivotPlanFront = -1.0f;
    res.frontAtPivot   = 100.0f;
    res.leftAtPivot    = 100.0f;
    res.rightAtPivot   = 100.0f;
    otgLogReset();

    const float half       = WHEELBASE_CM * 0.5f;
    const float R          = max(p.turnRadiusCm, half);
    const float k          = (R - half) / (R + half);           // inner / outer wheel speed
    const float cellCentre = CELL_SIZE_CM * approachCells;      // turn cell centre, cm from the start
    const float pivotEnc   = cellCentre - R - p.pivotLeadCm;
    const float exitCm     = CELL_SIZE_CM * exitCells;          // stop point, from the turn cell centre
    const float expX       = dir * exitCm;                      // +x = right of the start heading
    const float expY       = cellCentre;
    // dir 0 = straight test: no turn, stop on the centre of the last cell, walls used all the way
    const float wallSteerEnd = (dir == 0) ? 1e6f
                             : cellCentre - CELL_SIZE_CM * 0.5f - SIDE_SENSOR_AHEAD_CM - 1.0f;
    float pivotAt = (dir == 0) ? 1e6f : pivotEnc;
    res.pivotPlanEnc = pivotEnc;

    // side readings to start with (one each)
    float lBuf[3], rBuf[3];
    float l0 = readUltrasonic(PIN_ULTRA_LEFT_TRIG, PIN_ULTRA_LEFT_ECHO);
    delay(25);
    float r0 = readUltrasonic(PIN_ULTRA_RIGHT_TRIG, PIN_ULTRA_RIGHT_ECHO);
    for (uint8_t i = 0; i < 3; i++) { lBuf[i] = l0; rBuf[i] = r0; }
    gyroUpdate();

    resetEncoders();

    uint8_t phase = PH_CRUISE;
    float x = 0, y = 0;
    float prevAvg = 0;
    long  pl = 0, pr = 0;                // for the speed samples
    long  turnL0 = 0, turnR0 = 0;        // encoder counts at the turn start
    unsigned long t0 = millis();
    unsigned long lastSample = t0, lastSensor = t0, tTurn = 0, tExit = 0;
    unsigned long stallLSince = 0, stallRSince = 0;
    bool  stallL = false, stallR = false;
    uint8_t sensorTurn = 0;              // 0 = front, 1 = left, 2 = right
    float lastFrontCm = 100.0f;
    float prevWallAt  = -100.0f;
    float dTurnEnd    = 0.0f;
    float speedAvg    = 0.0f;
    float cmdL = 0.0f, cmdR = 0.0f;      // duty sent to each wheel
    float bias = 0.0f;                   // heading correction from the walls (otgWallBias)
    unsigned long lastUs = micros();

    while (true) {
        gyroUpdate();
        unsigned long now = millis();
        unsigned long nowUs = micros();
        float loopDt = (nowUs - lastUs) * 1e-6f;
        lastUs = nowUs;
        long l, r;
        otgReadCounts(l, r);
        float avg  = (labs(l) + labs(r)) * 0.5f;
        float d    = avg / TICKS_PER_CM;
        float dd   = (avg - prevAvg) / TICKS_PER_CM;
        prevAvg    = avg;
        float yaw  = gyroYaw() - yaw0;
        float rate = gyroRate();
        float h = yaw * DEG_TO_RAD;
        x += dd * sin(h);
        y += dd * cos(h);
        float sideL = median3(lBuf);
        float sideR = median3(rBuf);

        // ---- sample for the log, and wheel stall check ----
        if (now - lastSample >= OTG_SAMPLE_MS) {
            float dt = (now - lastSample) / 1000.0f;
            lastSample = now;
            float vL = labs(l - pl) / TICKS_PER_CM / dt;
            float vR = labs(r - pr) / TICKS_PER_CM / dt;
            pl = l; pr = r;
            speedAvg = 0.5f * speedAvg + 0.5f * (vL + vR) * 0.5f;
            otgLogAdd(now - t0, d, yaw, rate, phase, 0, vL, vR, sideL, sideR, lastFrontCm);
            if (now - t0 > OTG_RAMP_MS + 200) {   // not while still starting up
                bool sl = cmdL >= OTG_STALL_DUTY && vL < OTG_STALL_CMS;
                bool sr = cmdR >= OTG_STALL_DUTY && vR < OTG_STALL_CMS;
                if (sl && !stallL) stallLSince = now;
                if (sr && !stallR) stallRSince = now;
                stallL = sl;
                stallR = sr;
                if (stallL && now - stallLSince >= OTG_STALL_MS) { res.aborted = true; res.reason = "left wheel stalled (caught on a wall?)"; break; }
                if (stallR && now - stallRSince >= OTG_STALL_MS) { res.aborted = true; res.reason = "right wheel stalled (caught on a wall?)"; break; }
            }
        }

        if (now - t0 > OTG_TOTAL_TIMEOUT_MS) { res.aborted = true; res.reason = "total timeout"; break; }

        // ---- ultrasonics: one every OTG_SENSOR_MS, not during the turn (they would stall it) ----
        if (phase != PH_TURN && now - lastSensor >= OTG_SENSOR_MS) {
            lastSensor = now;
            sensorTurn = (sensorTurn + 1) % 3;
            if (sensorTurn == 0) {
                float f = readUltrasonic(PIN_ULTRA_FRONT_TRIG, PIN_ULTRA_FRONT_ECHO);
                if (phase == PH_CRUISE) {
                    lastFrontCm = f;
                    if (f > 0.5f && f < OTG_FRONT_ABORT_CM) { res.aborted = true; res.reason = "wall ahead before the turn"; break; }
                    if (dir != 0 && p.frontTrigger && f > 0.5f && f < OTG_FRONT_USE_CM) {
                        float wallAt = encCm() + f;               // wall position, cm from the start
                        if (fabs(wallAt - prevWallAt) <= OTG_FRONT_CONFIRM_CM) {   // two readings agree
                            float plan = (wallAt + prevWallAt) * 0.5f - FRONT_CENTER_CM - R - p.pivotLeadCm;
                            if (fabs(plan - pivotEnc) <= OTG_FRONT_MAX_CORR) {     // the turn cell's wall
                                pivotAt            = plan;
                                res.pivotPlanFront = plan;
                                res.pivotSource    = 'F';
                            }
                        }
                        prevWallAt = wallAt;
                    }
                }
            } else if (sensorTurn == 1) {
                otgPushReading(lBuf, readUltrasonic(PIN_ULTRA_LEFT_TRIG, PIN_ULTRA_LEFT_ECHO));
            } else {
                otgPushReading(rBuf, readUltrasonic(PIN_ULTRA_RIGHT_TRIG, PIN_ULTRA_RIGHT_ECHO));
            }
            continue;   // the read took time: start the loop again with fresh gyro/encoders
        }

        if (phase == PH_CRUISE) {
            float duty = min(p.cruiseDuty,
                             OTG_START_DUTY + (p.cruiseDuty - OTG_START_DUTY) * (now - t0) / OTG_RAMP_MS);
            if (dir == 0) {   // straight test: slow down and stop on the last cell centre
                float remaining = cellCentre - d;
                float cap = OTG_END_DUTY + (p.cruiseDuty - OTG_END_DUTY) * remaining / OTG_DECEL_CM;
                duty = max(min(duty, cap), OTG_END_DUTY);
                if (remaining <= 0.3f) break;
            }
            // Side walls steer only until the side sensors reach the turn cell; from there the
            // gyro alone holds the heading (the turn cell's sides are open or only posts).
            float target = bias;
            if (d < wallSteerEnd) {
                otgWallBias(bias, sideL, sideR, rate, loopDt);
                target += otgWallYawOffset(sideL, sideR);
            }
            float steer = OTG_HEAD_KP * (yaw - target) + OTG_HEAD_KD * rate + OTG_FF_STEER;
            steer = constrain(steer, -OTG_CRUISE_STEER_MAX, OTG_CRUISE_STEER_MAX);
            cmdL = duty - steer;
            cmdR = duty + steer;
            setMotors(cmdL, cmdR);

            if (d >= pivotAt) {
                phase  = PH_TURN;
                tTurn  = now;
                turnL0 = l;
                turnR0 = r;
                res.pivotAtCm        = d;
                res.frontAtPivot     = lastFrontCm;
                res.leftAtPivot      = sideL;
                res.rightAtPivot     = sideR;
                res.yawAtPivot       = yaw;
                res.speedAtTurnStart = speedAvg;
            }
        } else if (phase == PH_TURN) {
            float outerCnt = (dir > 0) ? labs(l - turnL0) : labs(r - turnR0);
            float innerCnt = (dir > 0) ? labs(r - turnR0) : labs(l - turnL0);
            float inner = 0.0f;
            if (k > 0.001f) {   // arc: inner wheel follows the outer one at ratio k
                float vOut = OTG_V_PER_DUTY * p.outerDuty - OTG_V_OFFSET;
                float ff   = (k * vOut + OTG_V_OFFSET) / OTG_V_PER_DUTY;
                inner = constrain(ff + OTG_ARC_KP * (k * outerCnt - innerCnt), 0.0f, p.outerDuty);
            }
            cmdL = (dir > 0) ? p.outerDuty : inner;
            cmdR = (dir > 0) ? inner : p.outerDuty;
            setMotors(cmdL, cmdR);

            float ang = dir * yaw;
            float rt  = dir * rate;
            if (rt > res.peakRate) res.peakRate = rt;

            if (ang + rt * p.endLeadS >= 90.0f) {
                phase    = PH_EXIT;
                tExit    = now;
                dTurnEnd = d;
                res.turnMs       = now - tTurn;
                res.yawAtTurnEnd = yaw;
                for (uint8_t i = 0; i < 3; i++) { lBuf[i] = 100.0f; rBuf[i] = 100.0f; }   // old corridor
            } else if (ang > 130.0f) {
                res.aborted = true; res.reason = "turned past 130 deg"; break;
            } else if (now - tTurn > OTG_TURN_TIMEOUT_MS) {
                res.aborted = true; res.reason = "turn timeout"; break;
            }
        } else {   // PH_EXIT
            float heading = dir * 90.0f;
            if (now - tExit > 200 && fabs(yaw - heading) > OTG_EXIT_MAX_YAW_ERR) {
                res.aborted = true; res.reason = "heading lost after the turn (caught on a wall?)"; break;
            }
            float remaining = exitCm - dir * x;
            float duty = p.exitStartDuty + (p.cruiseDuty - p.exitStartDuty) * (now - tExit) / p.exitRampMs;
            duty = min(duty, p.cruiseDuty);
            float cap = OTG_END_DUTY + (p.cruiseDuty - OTG_END_DUTY) * remaining / OTG_DECEL_CM;
            duty = max(min(duty, cap), OTG_END_DUTY);

            float target = heading + bias;
            if (d - dTurnEnd >= OTG_EXIT_WALL_CM) {
                otgWallBias(bias, sideL, sideR, rate, loopDt);
                target += otgWallYawOffset(sideL, sideR);
            }
            float steer = OTG_HEAD_KP * (yaw - target) + OTG_HEAD_KD * rate + OTG_FF_STEER;
            steer = constrain(steer, -OTG_EXIT_STEER_MAX, OTG_EXIT_STEER_MAX);
            float lp = max(duty - steer, 0.0f);
            float rp = max(duty + steer, 0.0f);
            if (lp > 0 && lp < MIN_DUTY_LEFT)  lp = MIN_DUTY_LEFT;
            if (rp > 0 && rp < MIN_DUTY_RIGHT) rp = MIN_DUTY_RIGHT;
            cmdL = lp;
            cmdR = rp;
            setMotors(lp, rp);

            if (remaining <= 0.3f) break;
        }
    }

    // ---- stop and settle ----
    stopMotors();
    unsigned long s = millis();
    while (millis() - s < 400) gyroUpdate();
    res.finalYaw = gyroYaw() - yaw0;
    res.yawError = res.finalYaw - dir * 90.0f;
    res.estX     = x;
    res.estY     = y;
    res.expX     = expX;
    res.expY     = expY;
    res.totalMs  = millis() - t0;
    return res;
}

void otgPrintResult(const OtgResult &r, int8_t dir) {
    Serial.print(F("OTG RESULT "));
    Serial.print(dir > 0 ? F("right") : dir < 0 ? F("left") : F("straight"));
    if (r.aborted) { Serial.print(F(" ABORTED: ")); Serial.print(r.reason); }
    Serial.print(F(" src="));          Serial.print(r.pivotSource);
    Serial.print(F(" planEnc="));      Serial.print(r.pivotPlanEnc, 1);
    Serial.print(F(" planFront="));    Serial.print(r.pivotPlanFront, 1);
    Serial.print(F(" pivotAtCm="));    Serial.print(r.pivotAtCm, 1);
    Serial.print(F(" F="));            Serial.print(r.frontAtPivot, 1);
    Serial.print(F(" L="));            Serial.print(r.leftAtPivot, 1);
    Serial.print(F(" R="));            Serial.print(r.rightAtPivot, 1);
    Serial.print(F(" yawAtPivot="));   Serial.print(r.yawAtPivot, 1);
    Serial.print(F(" vStart="));       Serial.print(r.speedAtTurnStart, 1);
    Serial.print(F(" turnMs="));       Serial.print(r.turnMs, 0);
    Serial.print(F(" peakRate="));     Serial.print(r.peakRate, 0);
    Serial.print(F(" yawAtTurnEnd=")); Serial.print(r.yawAtTurnEnd, 1);
    Serial.print(F(" finalYaw="));     Serial.print(r.finalYaw, 1);
    Serial.print(F(" yawErr="));       Serial.print(r.yawError, 1);
    Serial.print(F(" est(x,y)=("));    Serial.print(r.estX, 1); Serial.print(',');
    Serial.print(r.estY, 1);           Serial.print(F(") exp(x,y)=("));
    Serial.print(r.expX, 1);           Serial.print(',');
    Serial.print(r.expY, 1);           Serial.print(F(") totalMs="));
    Serial.println(r.totalMs);
}

void otgPrintLog() {
    otgLogFinish();
    for (uint16_t i = 0; i < sampleN; i++) {
        const OtgSample &s = samples[i];
        Serial.print(F("o t="));   Serial.print(s.t);
        Serial.print(F(" leg="));  Serial.print(s.phase >> 2);
        Serial.print(F(" ph="));   Serial.print(s.phase & 3);
        Serial.print(F(" d="));    Serial.print(s.d10 / 10.0f, 1);
        Serial.print(F(" yaw="));  Serial.print(s.yaw10 / 10.0f, 1);
        Serial.print(F(" r="));    Serial.print(s.rate);
        Serial.print(F(" vL="));   Serial.print(s.vL);
        Serial.print(F(" vR="));   Serial.print(s.vR);
        Serial.print(F(" L="));    Serial.print(s.sL10 / 10.0f, 1);
        Serial.print(F(" R="));    Serial.print(s.sR10 / 10.0f, 1);
        Serial.print(F(" F="));    Serial.println(s.front);
    }
}

// Teleplot: one line per value, with the sample time, so the whole run is plotted after it ends
// (printing during the run would stall the control loop). Side readings are clipped to 10 cm
// (open sides read 25.5) and the front to 60 cm, so the plots keep a useful scale.
static void tp(const __FlashStringHelper *name, uint16_t t, float v, uint8_t dec) {
    Serial.print('>');  Serial.print(name);
    Serial.print(':');  Serial.print(t);
    Serial.print(':');  Serial.println(v, dec);
}

void otgPrintTeleplot() {
    otgLogFinish();
    for (uint16_t i = 0; i < sampleN; i++) {
        const OtgSample &s = samples[i];
        tp(F("yawErr"), s.t, s.yaw10 / 10.0f, 1);
        tp(F("rate"),   s.t, s.rate, 0);
        tp(F("L"),      s.t, min(s.sL10 / 10.0f, 10.0f), 1);
        tp(F("R"),      s.t, min(s.sR10 / 10.0f, 10.0f), 1);
        tp(F("F"),      s.t, min((float)s.front, 60.0f), 0);
        tp(F("vL"),     s.t, s.vL, 0);
        tp(F("vR"),     s.t, s.vR, 0);
        tp(F("leg"),    s.t, s.phase >> 2, 0);
        tp(F("phase"),  s.t, s.phase & 3, 0);
    }
}
