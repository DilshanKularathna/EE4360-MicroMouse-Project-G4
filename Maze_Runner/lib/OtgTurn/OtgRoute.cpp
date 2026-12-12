#include "OtgRoute.h"
#include "OtgInternal.h"
#include "config.h"      // CELL_SIZE_CM, WHEELBASE_CM, TICKS_PER_CM, FRONT_CENTER_CM, pins (read only)
#include "globals.h"
#include "MotorDriver.h"
#include "Gyro.h"
#include "Ultrasonic.h"
#include "Sensing.h"     // median3
#include "Turns.h"       // turnBy, headingRef (turn on the spot at the start)

enum { RP_CRUISE = 0, RP_TURN = 1 };

#define OTG_MAX_LEGS OTG_MAX_TURNS

struct Leg {
    uint8_t dir;         // maze direction of travel
    uint8_t cells;       // cells to drive (last one = the turn cell, or the goal)
    uint8_t cell;        // start cell (its centre is where the leg is measured from)
    float   sx, sy;      // start cell centre, cm (x East, y North, start cell = 0,0)
    int8_t  turnAfter;   // +1 right, -1 left, 0 = last leg (stop)
    int8_t  wallK;       // first wall ahead: on the far side of the cell k steps from the start (-1 = none)
};
static Leg legs[OTG_MAX_LEGS];
static OtgRouteResult res;
const char *const OTG_REASON_SAFETY = "SAFETY STOP: wall ahead within stopping distance";
OtgRouteResult &otgRouteResultBuffer() { return res; }

static const int8_t UX[4] = {0, 1, 0, -1};   // North, East, South, West
static const int8_t UY[4] = {1, 0, -1, 0};

static int8_t firstWallAhead(const Maze &m, uint8_t cell, uint8_t dir) {
    for (int8_t k = 0; k < 16 && cell != MAZE_NO_CELL; k++) {
        if (m.hasWall(cell, dir)) return k;
        cell = m.neighbour(cell, dir);
    }
    return -1;
}

static const OtgRouteResult &refuse(const char *why, bool rolling) {
    if (rolling) stopMotors();             // a rolling start must not drive on without control
    res.aborted = true;
    res.reason  = why;
    return res;
}

// Fills legs[] from the moves. count: in = moves, out = legs (a last turn on the goal is dropped).
// nullptr = ok (count may be 0: nothing to drive), else why the route cannot be driven on-the-go.
static const char *buildLegs(const Maze &maze, uint8_t startCell, uint8_t startDir,
                             const Move moves[], int &count, bool rolling) {
    while (count > 0 && moves[count - 1].cells == 0) count--;   // a last turn on the goal: not needed
    if (count <= 0) return nullptr;
    if (count > OTG_MAX_LEGS) return "route too long";
    if (rolling && moves[0].turn != 0) return "rolling start needs a straight first move";

    uint8_t dir  = (startDir + moves[0].turn + 4) & 3;
    uint8_t cell = startCell;
    float   sx = 0.0f, sy = 0.0f;
    for (int i = 0; i < count; i++) {
        if (i > 0) {
            if (moves[i].turn != 1 && moves[i].turn != -1) return "U-turn or straight join in the route - use the normal goal run";
            dir = (dir + moves[i].turn + 4) & 3;
        }
        if (moves[i].cells == 0) return "zero-length leg in the route - use the normal goal run";
        Leg &L = legs[i];
        L.dir       = dir;
        L.cells     = moves[i].cells;
        L.cell      = cell;
        L.sx        = sx;
        L.sy        = sy;
        L.turnAfter = (i + 1 < count) ? moves[i + 1].turn : 0;
        L.wallK     = firstWallAhead(maze, cell, dir);
        for (uint8_t c = 0; c < L.cells && cell != MAZE_NO_CELL; c++) cell = maze.neighbour(cell, dir);
        if (cell == MAZE_NO_CELL) return "route leaves the maze";
        sx += UX[dir] * L.cells * CELL_SIZE_CM;
        sy += UY[dir] * L.cells * CELL_SIZE_CM;
    }
    return nullptr;
}

const char *otgRouteCheck(const Maze &maze, uint8_t startCell, uint8_t startDir,
                          const Move moves[], int count, bool rolling) {
    if (count <= 0) return "empty route";
    const char *why = buildLegs(maze, startCell, startDir, moves, count, rolling);
    if (!why && count <= 0) why = "nothing to drive";
    return why;
}

const OtgRouteResult &otgDriveRoute(const Maze &maze, uint8_t startCell, uint8_t startDir,
                                    const Move moves[], int count, const OtgParams &p,
                                    const OtgRouteStart &how) {
    const bool rolling = how.startDuty > 0.0f;
    const bool rollOut = how.exitDuty > 0.0f;
    memset(&res, 0, sizeof(res));
    otgLogReset();

    // ---- legs ----
    const char *why = buildLegs(maze, startCell, startDir, moves, count, rolling);
    if (why) return refuse(why, rolling);
    if (count <= 0) {                      // nothing to drive
        if (rolling) stopMotors();
        return res;
    }
    res.legs = count;

    // ---- first turn on the spot (robot is stationary; never with a rolling start) ----
    if (!rolling && moves[0].turn != 0) {
        turnBy(moves[0].turn * 90.0f);
        gyroWait(150);
    }
    const float yaw0    = headingRef;              // gyro angle of legs[0].dir
    const float dir0Deg = legs[0].dir * 90.0f;
    const float half    = WHEELBASE_CM * 0.5f;
    const float R       = max(p.turnRadiusCm, half);
    const float k       = (R - half) / (R + half);
    const float vCruise = max(OTG_V_PER_DUTY * p.cruiseDuty - OTG_V_OFFSET, 1.0f);   // cm/s, speed table

    // Safety stop floor on legs that end in a turn: the closest front reading a planned turn start
    // can give (turn start pushed later by the full yaw compensation), minus a margin
    const float turnFloor = FRONT_CENTER_CM + R - OTG_PIVOT_YAW_COMP_MAX - SAFETY_FLOOR_MARGIN_CM;

    // side readings to start with. Rolling start: none (two blocking reads + 25 ms would be driven
    // blind); the walls are used once fresh readings have come in.
    float lBuf[3], rBuf[3];
    float l0 = 100.0f, r0 = 100.0f;
    if (!rolling) {
        l0 = readUltrasonic(PIN_ULTRA_LEFT_TRIG, PIN_ULTRA_LEFT_ECHO);
        delay(25);
        r0 = readUltrasonic(PIN_ULTRA_RIGHT_TRIG, PIN_ULTRA_RIGHT_ECHO);
    }
    for (uint8_t i = 0; i < 3; i++) { lBuf[i] = l0; rBuf[i] = r0; }
    // rolling start: the first reading of each side fills its whole buffer, so the wall steering
    // starts after one reading (~50 / 75 ms), not after the median of three (~125 / 150 ms). A
    // 1-cell first leg uses the walls only for its first ~9 cm.
    bool seedL = rolling, seedR = rolling;
    gyroUpdate();
    resetEncoders();

    uint8_t li    = 0;          // current leg
    uint8_t phase = RP_CRUISE;
    float   hdg   = 0.0f;       // heading target, deg from yaw0
    // axle position, cm (start cell centre = 0, 0); a rolling start is startAlong along leg 0
    float   x = UX[legs[0].dir] * how.startAlong, y = UY[legs[0].dir] * how.startAlong;
    float   prevAvg = 0.0f;
    long    pl = 0, pr = 0, turnL0 = 0, turnR0 = 0;
    unsigned long t0 = millis();
    unsigned long lastSample = t0, lastSensor = t0, tTurn = 0, tTurnEnd = 0;
    unsigned long tRamp = t0;
    float   rampFrom = rolling ? min(how.startDuty, p.cruiseDuty) : OTG_START_DUTY, rampMs = OTG_RAMP_MS;
    unsigned long stallLSince = 0, stallRSince = 0;
    bool    stallL = false, stallR = false;
    uint8_t sensorTurn = rolling ? 2 : 0;   // next read = (sensorTurn + 1) % 3: rolling = front first
    float   prevWallAt = -100.0f;
    float   dTurnEnd   = 0.0f;
    char    legSrc = 'E';
    float   legFix = 0.0f;
    int8_t  turnDir = 0;
    float   turnStartHdg = 0.0f;
    float   along = 0.0f;
    float   cmdL = 0.0f, cmdR = 0.0f;
    bool    done = false;
    float   frontNow = 255.0f;   // latest front reading (logged with every sample)
    float   bias = 0.0f;         // heading correction from the walls (otgWallBias), kept across turns
    unsigned long lastUs = micros();
    // robot speed from the last log sample (cm/s); rolling start: from the start duty until then
    float   vNow = rolling ? max(OTG_V_PER_DUTY * how.startDuty - OTG_V_OFFSET, 0.0f) : 0.0f;
    float   legMinL = 100.0f, legMinR = 100.0f;   // closest side readings on this leg
    float   exitOver = 0.0f;                 // overshoot after the last turn (deg)
    auto side10 = [](float v) -> uint8_t { return (uint8_t)constrain(v * 10.0f, 0.0f, 255.0f); };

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
        // dead reckoning on the wall-corrected heading: the robot holds yaw = hdg + bias and then
        // really drives along the corridor (run 2026-12-04: raw yaw with bias -4 put the position
        // 7 cm sideways over an F4, and after the next turn a real wall looked 10-15 cm too close)
        float h = (yaw - bias + dir0Deg) * DEG_TO_RAD;
        x += dd * sin(h);
        y += dd * cos(h);

        Leg &L = legs[li];
        const float ux = UX[L.dir], uy = UY[L.dir];
        const float legCm = L.cells * CELL_SIZE_CM;
        along = (x - L.sx) * ux + (y - L.sy) * uy;
        float sideL = median3(lBuf);
        float sideR = median3(rBuf);
        if (phase == RP_CRUISE) {
            legMinL = min(legMinL, sideL);
            legMinR = min(legMinR, sideR);
            if (li > 0 && now - tTurnEnd < 500) exitOver = max(exitOver, turnDir * (yaw - hdg));
        }

        // ---- log sample, wheel stall check ----
        if (now - lastSample >= OTG_ROUTE_SAMPLE_MS) {
            float dt = (now - lastSample) / 1000.0f;
            lastSample = now;
            float vL = labs(l - pl) / TICKS_PER_CM / dt;
            float vR = labs(r - pr) / TICKS_PER_CM / dt;
            pl = l; pr = r;
            vNow = (vL + vR) * 0.5f;
            otgLogAdd(now - t0, along, yaw - hdg, rate, phase, li, vL, vR, sideL, sideR, frontNow);
            if (now - t0 > OTG_RAMP_MS + 200) {
                bool sl = cmdL >= OTG_STALL_DUTY && vL < OTG_STALL_CMS;
                bool sr = cmdR >= OTG_STALL_DUTY && vR < OTG_STALL_CMS;
                if (sl && !stallL) stallLSince = now;
                if (sr && !stallR) stallRSince = now;
                stallL = sl;
                stallR = sr;
                if (stallL && now - stallLSince >= 2 * OTG_ROUTE_SAMPLE_MS + OTG_STALL_MS) { res.reason = "left wheel stalled (caught on a wall?)"; break; }
                if (stallR && now - stallRSince >= 2 * OTG_ROUTE_SAMPLE_MS + OTG_STALL_MS) { res.reason = "right wheel stalled (caught on a wall?)"; break; }
            }
        }
        if (now - t0 > OTG_ROUTE_TIMEOUT_MS) { res.reason = "timeout"; break; }

        // ---- ultrasonics: one every OTG_SENSOR_MS, not during a turn ----
        if (phase != RP_TURN && now - lastSensor >= OTG_SENSOR_MS) {
            lastSensor = now;
            sensorTurn = (sensorTurn + 1) % 3;
            if (sensorTurn == 0) {
                float f = readUltrasonic(PIN_ULTRA_FRONT_TRIG, PIN_ULTRA_FRONT_ECHO);
                frontNow = f;
                bool finalApproach = L.turnAfter == 0 && along > legCm - 8.0f;
                if (f > 0.5f && f < OTG_FRONT_ABORT_CM && !finalApproach) { res.reason = "wall ahead too close"; break; }
                if (how.safetyStop) {
                    // the reading the map expects here: wall on the far side of cell wallK
                    float expect = (L.wallK >= 0) ? L.wallK * CELL_SIZE_CM + FRONT_CENTER_CM - along : -1.0f;
                    float floorCm = (L.turnAfter != 0) ? turnFloor : 0.0f;
                    if (safetyFrontDanger(f, vNow, expect, floorCm)) {
                        safetyNoteTrip();
                        res.reason     = OTG_REASON_SAFETY;
                        res.wallAtStop = along + f;
                        res.corrAtStop = expect;   // the reading the map expected (-1 = no wall)
                        break;
                    }
                }
                if (p.frontTrigger && f > 0.5f && f < OTG_ROUTE_FRONT_USE_CM && L.wallK >= 0 &&
                    fabs(yaw - hdg - bias) < 5.0f) {
                    long l2, r2;
                    otgReadCounts(l2, r2);
                    float alongNow = along + ((labs(l2) + labs(r2)) * 0.5f - avg) / TICKS_PER_CM;
                    float wallAt   = alongNow + f;          // wall, cm from the leg start cell centre
                    bool  fixed    = false;
                    if (fabs(wallAt - prevWallAt) <= OTG_FRONT_CONFIRM_CM) {   // two readings agree
                        float cw   = (wallAt + prevWallAt) * 0.5f - FRONT_CENTER_CM;   // its cell centre
                        float corr = L.wallK * CELL_SIZE_CM - cw;
                        // far readings may be a post / wall corner echo: smaller corrections only
                        float maxCorr = (f > OTG_ROUTE_FAR_CM) ? OTG_FRONT_MAX_CORR_FAR : OTG_FRONT_MAX_CORR;
                        if (fabs(corr) <= maxCorr) {
                            x += corr * ux;
                            y += corr * uy;
                            prevWallAt = wallAt + corr;
                            legSrc = 'F';
                            legFix = corr;
                            fixed  = true;
                        } else if (corr > 10.0f && f < OTG_ROUTE_UNMAPPED_CM) {   // wall well before the
                            // one in the map, seen close enough to trust (run 2026-12-03: an echo at
                            // 48-68 cm put a "wall" 7 cm past the goal cell and stopped the run)
                            res.reason = "wall ahead that is not in the map";
                            res.corrAtStop = corr;
                            res.wallAtStop = wallAt;
                            break;
                        }
                    }
                    if (!fixed) prevWallAt = wallAt;
                }
            } else if (sensorTurn == 1) {
                float v = readUltrasonic(PIN_ULTRA_LEFT_TRIG, PIN_ULTRA_LEFT_ECHO);
                if (seedL && v >= 0.0f) { lBuf[0] = lBuf[1] = lBuf[2] = v; seedL = false; }
                else otgPushReading(lBuf, v);
            } else {
                float v = readUltrasonic(PIN_ULTRA_RIGHT_TRIG, PIN_ULTRA_RIGHT_ECHO);
                if (seedR && v >= 0.0f) { rBuf[0] = rBuf[1] = rBuf[2] = v; seedR = false; }
                else otgPushReading(rBuf, v);
            }
            continue;   // the read took time: fresh gyro/encoders first
        }

        if (phase == RP_CRUISE) {
            bool afterTurn = li > 0 && d - dTurnEnd < OTG_EXIT_WALL_CM;
            if (li > 0 && now - tTurnEnd > 200 && fabs(yaw - hdg - bias) > OTG_EXIT_MAX_YAW_ERR) {
                res.reason = "heading lost (caught on a wall?)";
                break;
            }

            float duty = rampFrom + (p.cruiseDuty - rampFrom) * (now - tRamp) / rampMs;
            duty = min(duty, p.cruiseDuty);
            if (L.turnAfter == 0) {   // last leg: slow down and stop on the goal cell centre
                // (roll out: slow down only to how.exitDuty and return there, motors running)
                const float endDuty = rollOut ? min(how.exitDuty, p.cruiseDuty) : OTG_END_DUTY;
                float remaining = legCm - along;
                float cap = endDuty + (p.cruiseDuty - endDuty) * remaining / p.decelCm;
                duty = max(min(duty, cap), endDuty);
                if (remaining <= 0.3f) { done = true; break; }
            }

            // side walls: not just after a turn, not once the side sensors are in the turn cell
            bool walls = !afterTurn &&
                         (L.turnAfter == 0 || along < legCm - CELL_SIZE_CM * 0.5f - SIDE_SENSOR_AHEAD_CM - 1.0f);
            float target = hdg + bias;
            if (walls) {
                otgWallBias(p, bias, sideL, sideR, rate, loopDt);
                target += otgWallYawOffset(p, sideL, sideR);
            }
            float steerMax = afterTurn ? OTG_EXIT_STEER_MAX : OTG_CRUISE_STEER_MAX;
            float steer = OTG_HEAD_KP * (yaw - target) + p.headKd * rate + OTG_FF_STEER;
            steer = constrain(steer, -steerMax, steerMax);
            float lp = max(duty - steer, 0.0f);
            float rp = max(duty + steer, 0.0f);
            if (lp > 0 && lp < MIN_DUTY_LEFT)  lp = MIN_DUTY_LEFT;
            if (rp > 0 && rp < MIN_DUTY_RIGHT) rp = MIN_DUTY_RIGHT;
            cmdL = lp;
            cmdR = rp;
            setMotors(lp, rp);

            // OTG_PIVOT_LEAD_SKEW_CM: right turn (+1) -> smaller lead, left turn (-1) -> bigger lead.
            // OTG_PIVOT_YAW_COMP: already rotated toward the turn (a short leg between two turns the
            // same way: the first exit is still turning) = the turn would cut the corner -> start later.
            // Runs 2026-12-04: turn 18 started 6-12 deg rotated and came out 1.5-3 cm on the inner side.
            float preRot  = L.turnAfter * (yaw - hdg - bias);   // deg, + = toward the turn
            float yawComp = constrain(p.yawComp * preRot, -OTG_PIVOT_YAW_COMP_MAX, OTG_PIVOT_YAW_COMP_MAX);
            // Lead scaled with the speed at the turn: the lead covers the roll before the inner wheel
            // stops, and that roll grows with speed. p.pivotLeadCm = the lead at cruise speed. Runs
            // 2026-12-04: turns after 1-cell legs (~40 cm/s, the robot is still ramping up after the
            // last turn) came out 1-2 cm on the inner side with the lead tuned on ~62 cm/s turns.
            float leadCm  = p.pivotLeadCm * constrain(vNow / vCruise, 0.0f, 1.0f);
            if (L.turnAfter != 0 &&
                along >= legCm - R - (leadCm - L.turnAfter * p.leadSkewCm - yawComp)) {
                // sideways position: the robot got past the posts, so it is within the clearance of
                // the leg centre line. Nothing else corrects this, and after the turn it becomes the
                // position along the next leg.
                float lat     = (x - L.sx) * uy - (y - L.sy) * ux;   // + = right of the leg line
                float latKeep = constrain(lat, -OTG_LATERAL_MAX_CM, OTG_LATERAL_MAX_CM);
                x += (latKeep - lat) * uy;
                y -= (latKeep - lat) * ux;
                phase        = RP_TURN;
                turnDir      = L.turnAfter;
                turnStartHdg = hdg + bias;   // turn 90 deg from the corrected heading
                tTurn        = now;
                turnL0       = l;
                turnR0       = r;
                if (res.turns > 0) res.turn[res.turns - 1].over10 = (int16_t)(exitOver * 10.0f);
                if (res.turns < OTG_MAX_TURNS) {
                    OtgTurnRecord &t = res.turn[res.turns];
                    t.vPivot     = (uint8_t)constrain(vNow, 0.0f, 255.0f);
                    t.minL10     = side10(legMinL);
                    t.minR10     = side10(legMinR);
                    t.over10     = 0;
                    t.dir        = turnDir;
                    t.src        = legSrc;
                    t.corrCm     = legFix;
                    t.pivotAlong = along;
                    t.yawAtPivot = yaw - hdg;
                    t.sideL      = sideL;
                    t.sideR      = sideR;
                    t.lat10      = (int16_t)constrain(lat * 10.0f, -32000.0f, 32000.0f);
                    t.bias10     = (int16_t)(bias * 10.0f);
                }
            }
        } else {   // RP_TURN
            float outerCnt = (turnDir > 0) ? labs(l - turnL0) : labs(r - turnR0);
            float innerCnt = (turnDir > 0) ? labs(r - turnR0) : labs(l - turnL0);
            float inner = 0.0f;
            if (k > 0.001f) {
                float vOut = OTG_V_PER_DUTY * p.outerDuty - OTG_V_OFFSET;
                float ff   = (k * vOut + OTG_V_OFFSET) / OTG_V_PER_DUTY;
                inner = constrain(ff + OTG_ARC_KP * (k * outerCnt - innerCnt), 0.0f, p.outerDuty);
            }
            cmdL = (turnDir > 0) ? p.outerDuty : inner;
            cmdR = (turnDir > 0) ? inner : p.outerDuty;
            setMotors(cmdL, cmdR);

            float ang = turnDir * (yaw - turnStartHdg);
            float rt  = turnDir * rate;
            if (ang + rt * p.endLeadS >= 90.0f) {
                if (res.turns < OTG_MAX_TURNS) res.turn[res.turns++].turnMs = (uint16_t)(now - tTurn);
                hdg     += turnDir * 90.0f;
                li++;
                res.legsDone = li;
                phase    = RP_CRUISE;
                tTurnEnd = now;
                dTurnEnd = d;
                tRamp    = now;
                rampFrom = p.exitStartDuty;
                rampMs   = p.exitRampMs;
                prevWallAt = -100.0f;
                legSrc   = 'E';
                legFix   = 0.0f;
                for (uint8_t i = 0; i < 3; i++) { lBuf[i] = 100.0f; rBuf[i] = 100.0f; }   // old corridor
                legMinL  = 100.0f;
                legMinR  = 100.0f;
                exitOver = 0.0f;
            } else if (ang > 130.0f) {
                res.reason = "turned past 130 deg"; break;
            } else if (now - tTurn > OTG_TURN_TIMEOUT_MS) {
                res.reason = "turn timeout"; break;
            }
        }
    }

    if (!(done && rollOut)) {              // roll out: the caller takes over with the motors running
        stopMotors();
        unsigned long s = millis();
        while (millis() - s < 400) gyroUpdate();
    }
    res.aborted     = !done;
    if (done) res.legsDone = res.legs;
    res.finalAlong  = along;
    res.frontAtStop = frontNow;
    res.finalLegCm  = legs[li].cells * CELL_SIZE_CM;
    res.finalYawErr = (gyroYaw() - yaw0) - hdg;
    res.finalBias   = bias;
    res.totalMs     = millis() - t0;
    if (res.turns > 0 && li > 0 && phase == RP_CRUISE) res.turn[res.turns - 1].over10 = (int16_t)(exitOver * 10.0f);
    res.lastMinL10  = side10(legMinL);
    res.lastMinR10  = side10(legMinR);
    return res;
}

void otgPrintRouteResult(const OtgRouteResult &r) {
    Serial.print(F("OTG ROUTE "));
    if (r.aborted) { Serial.print(F("ABORTED: ")); Serial.print(r.reason ? r.reason : "?"); }
    else           Serial.print(F("AT THE GOAL"));
    Serial.print(F("  legs "));      Serial.print(r.legsDone); Serial.print('/'); Serial.print(r.legs);
    Serial.print(F("  time "));      Serial.print(r.totalMs / 1000.0f, 2); Serial.print(F(" s"));
    Serial.print(F("  stop at "));   Serial.print(r.finalAlong, 1);
    Serial.print(F(" of "));         Serial.print(r.finalLegCm, 1);
    Serial.print(F(" cm  yawErr=")); Serial.print(r.finalYawErr, 1);
    Serial.print(F("  wallBias="));  Serial.print(r.finalBias, 1);
    Serial.print(F("  frontAtStop=")); Serial.print(r.frontAtStop, 1);
    Serial.print(F("  wallAt=")); Serial.print(r.wallAtStop, 1);
    Serial.print(F("  corr=")); Serial.print(r.corrAtStop, 1);
    Serial.print(F("  lastLegMinL=")); Serial.print(r.lastMinL10 / 10.0f, 1);
    Serial.print(F(" lastLegMinR="));  Serial.println(r.lastMinR10 / 10.0f, 1);
    for (uint8_t i = 0; i < r.turns; i++) {
        const OtgTurnRecord &t = r.turn[i];
        Serial.print(F("  turn "));       Serial.print(i + 1);
        Serial.print(t.dir > 0 ? F(" R") : F(" L"));
        Serial.print(F(" src="));         Serial.print(t.src);
        Serial.print(F(" corr="));        Serial.print(t.corrCm, 1);
        Serial.print(F(" pivotAt="));     Serial.print(t.pivotAlong, 1);
        Serial.print(F(" yawAtPivot="));  Serial.print(t.yawAtPivot, 1);
        Serial.print(F(" L="));           Serial.print(t.sideL, 1);
        Serial.print(F(" R="));           Serial.print(t.sideR, 1);
        Serial.print(F(" lat="));         Serial.print(t.lat10 / 10.0f, 1);
        Serial.print(F(" bias="));        Serial.print(t.bias10 / 10.0f, 1);
        Serial.print(F(" ms="));          Serial.print(t.turnMs);
        Serial.print(F(" v="));           Serial.print(t.vPivot);
        Serial.print(F(" over="));        Serial.print(t.over10 / 10.0f, 1);
        Serial.print(F(" legMinL="));     Serial.print(t.minL10 / 10.0f, 1);
        Serial.print(F(" legMinR="));     Serial.println(t.minR10 / 10.0f, 1);
    }
}
