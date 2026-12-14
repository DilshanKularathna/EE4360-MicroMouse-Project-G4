#include "EventLog.h"
#include "LineFollower.h"
#include <util/atomic.h>
#include "config.h"
#include "globals.h"
#include "MotorDriver.h"
#include "StatusLed.h"
#include <avr/eeprom.h>
#include <stddef.h>

#define NUM_SENSORS NUM_IR_SENSORS

static int whiteValues[NUM_SENSORS];
static int blackValues[NUM_SENSORS];
static int rawSensors[NUM_SENSORS];
static int normalizedSensors[NUM_SENSORS];
static bool blackFlags[NUM_SENSORS];
static uint8_t blackCount = 0;
static int rawMin = 0, rawMax = 0;   // spread of the 8 raw readings (contrast)

static int   lastLineError = 0;
static float lineIntegral  = 0;

// ================================================================
// SENSORS
// ================================================================
void lineSetCalibration(const int *white, const int *black) {
    for (int i = 0; i < NUM_SENSORS; i++) {
        whiteValues[i] = white[i];
        blackValues[i] = black[i];
    }
}

// ---- Calibration saved in EEPROM (IR_CAL_ADDR): 'I' 'R', white[8], black[8], checksum ----
struct IrCal {
    uint8_t m0, m1;
    int     white[NUM_SENSORS];
    int     black[NUM_SENSORS];
    uint8_t sum;
};
static bool calFromEeprom = false;

static uint8_t calSum(const IrCal &c) {
    const uint8_t *p = (const uint8_t *)&c;
    uint8_t s = 0x3C;
    for (size_t i = 0; i < offsetof(IrCal, sum); i++) s = (uint8_t)((s << 1) | (s >> 7)) ^ p[i];
    return s;
}

static bool calLoad(IrCal &c) {
    elogHold();
    eeprom_read_block(&c, (const void *)IR_CAL_ADDR, sizeof(c));
    elogRelease();
    if (c.m0 != 'I' || c.m1 != 'R' || c.sum != calSum(c)) return false;
    for (int i = 0; i < NUM_SENSORS; i++)
        if (c.black[i] - c.white[i] < IR_CAL_MIN_RANGE) return false;
    return true;
}

void lineBegin() {
    if (PIN_IR_EN >= 0) pinMode(PIN_IR_EN, OUTPUT);       // -1 = EN wired to 5V
    if (PIN_IR_EN >= 0) digitalWrite(PIN_IR_EN, HIGH);
    lineSetCalibration(WHITE_VALUES, BLACK_VALUES);
#ifndef IR_CAL_FROM_EEPROM
#define IR_CAL_FROM_EEPROM 1   // 0 = always the config.h values (env mission_full_oldcal)
#endif
    IrCal c;
    calFromEeprom = IR_CAL_FROM_EEPROM && calLoad(c);
    if (calFromEeprom) lineSetCalibration(c.white, c.black);
    lineReset();
}

bool lineCalibrationSaved() { return calFromEeprom; }

void linePrintCalibration(Print &out) {
    out.print(calFromEeprom ? F("IR cal (EEPROM) W/B:") : F("IR cal (config.h) W/B:"));
    for (int i = 0; i < NUM_SENSORS; i++) {
        out.print(' '); out.print(whiteValues[i]); out.print('/'); out.print(blackValues[i]);
    }
    out.println();
}

bool lineCalibrateByHand() {
    stopMotors();
    int w[NUM_SENSORS], b[NUM_SENSORS];
    for (int i = 0; i < NUM_SENSORS; i++) { w[i] = 1023; b[i] = 0; }
    unsigned long start = millis();
    while (millis() - start < IR_CAL_MS) {
        for (int i = 0; i < NUM_SENSORS; i++) {
            int v = analogRead(IR_PINS[i]);
            if (v < w[i]) w[i] = v;
            if (v > b[i]) b[i] = v;
        }
        delay(5);
    }
    bool ok = true;
    for (int i = 0; i < NUM_SENSORS; i++) if (b[i] - w[i] < IR_CAL_MIN_RANGE) ok = false;
    // printed + logged either way, so a failed sweep can be seen
    Print *outs[2] = {&Serial, &elog};
    for (Print *o : outs) {
        o->print(ok ? F("IR calibration OK, saved. W/B:") : F("IR calibration FAILED (a sensor saw too little range), not saved. W/B:"));
        for (int i = 0; i < NUM_SENSORS; i++) { o->print(' '); o->print(w[i]); o->print('/'); o->print(b[i]); }
        o->println();
    }
    if (!ok) return false;
    IrCal c;
    c.m0 = 'I'; c.m1 = 'R';
    for (int i = 0; i < NUM_SENSORS; i++) { c.white[i] = w[i]; c.black[i] = b[i]; }
    c.sum = calSum(c);
    elogHold();
    eeprom_update_block(&c, (void *)IR_CAL_ADDR, sizeof(c));
    elogRelease();
    lineSetCalibration(w, b);
    calFromEeprom = true;
    return true;
}

void lineEraseCalibration() {
    elogHold();
    eeprom_update_byte((uint8_t *)IR_CAL_ADDR, 0xFF);
    elogRelease();
    lineSetCalibration(WHITE_VALUES, BLACK_VALUES);
    calFromEeprom = false;
}

void lineReadSensors() {
    blackCount = 0;
    rawMin = 1023;
    rawMax = 0;
    for (int i = 0; i < NUM_SENSORS; i++) {
        rawSensors[i] = analogRead(IR_PINS[i]);

        blackFlags[i] = rawSensors[i] > (whiteValues[i] + blackValues[i]) / 2;
        if (blackFlags[i]) blackCount++;
        if (rawSensors[i] < rawMin) rawMin = rawSensors[i];
        if (rawSensors[i] > rawMax) rawMax = rawSensors[i];

        int clamped = constrain(rawSensors[i], whiteValues[i], blackValues[i]);
        float ratio = (float)(clamped - whiteValues[i]) / (float)(blackValues[i] - whiteValues[i]);
        if (LINE_IS_WHITE) ratio = 1.0f - ratio;
        float curvedRatio = pow(ratio, LINE_SENSOR_EXPONENT);
        normalizedSensors[i] = (int)(curvedRatio * 1000.0);
    }
}

int     lineRaw(uint8_t i)     { return rawSensors[i]; }
int     lineNorm(uint8_t i)    { return normalizedSensors[i]; }
bool    lineIsBlack(uint8_t i) { return blackFlags[i]; }
uint8_t lineBlackCount()       { return blackCount; }
uint8_t lineWhiteCount()       { return NUM_SENSORS - blackCount; }
int     lineContrast()         { return rawMax - rawMin; }

// ================================================================
// PID FOLLOWER (ir_02 followLinePID)
// ================================================================
static float  gainKp = LINE_KP;   // PID gains: config.h values unless lineSetGains() is called
static float  gainKd = LINE_KD;
void lineSetGains(float kp, float kd) { gainKp = kp; gainKd = kd; }

static bool   pivoting = false; // corner pivot running (line lost)
static int8_t pivotDir = 0;     // latched when the pivot starts: -1 = turn right, +1 = turn left
static int    lastSeenError = 0; // error the last time a sensor really saw the line (black)
static int8_t brakeDir = 0;     // pivot direction being braked after the pivot
static unsigned long brakeUntil = 0;

void lineReset() {
    lastLineError = 0;
    lineIntegral  = 0;
    pivoting      = false;
    pivotDir      = 0;
    lastSeenError = 0;
    brakeDir      = 0;
}

static bool lastLost = false;

int linePosition() {
    lineReadSensors();

    long weightedSum = 0;
    long totalValue  = 0;

    for (int i = 0; i < NUM_SENSORS; i++) {
        weightedSum += (long)normalizedSensors[i] * (i * 1000);
        totalValue += normalizedSensors[i];
    }

    lastLost = totalValue < LINE_LOST_SUM;
    if (lastLost) {
        return (lastSeenError < 0) ? 0 : 7000;
    }

    return weightedSum / totalValue;
}

LineStep lineFollowStepAt(bool driveMotors, float baseDuty, float cornerDuty, int slowError) {
    LineStep s;
    int position = linePosition();

    // Setpoint is center (3500)
    int error = position - 3500;

    float leftDuty, rightDuty;   // duty % straight to the bare-metal PWM (float: 800 steps at 20 kHz)

    // Corner pivot: starts when the line is lost, toward the side a sensor last really saw it
    // (black), latched for the whole pivot. Ends only when a sensor sees the line near the centre,
    // then a short counter-rotation (brake) stops the spin before the PID takes over.
    // Over the grey background (no sensor black) the sum can creep above LINE_LOST_SUM and give
    // a meaningless position; it must not choose, flip or end the pivot (2026-12-07: it sent
    // the robot back along the line it came from at the 90-degree corner).
    bool realLine = !lastLost && blackCount >= 1;
    if (lastLost && !pivoting) {
        pivoting = true;
        pivotDir = (lastSeenError < 0) ? -1 : 1;
        elog.println(pivotDir < 0 ? F("line: corner pivot right") : F("line: corner pivot left"));   // error < 0: line on the right (sensor 0 side)
    } else if (pivoting && realLine && abs(error) < LINE_PIVOT_EXIT_ERROR) {
        pivoting      = false;
        lastLineError = error;   // no derivative kick from the +-3500 of the lost phase
        lineIntegral  = 0;
        if (LINE_PIVOT_BRAKE_MS > 0) { brakeDir = pivotDir; brakeUntil = millis() + LINE_PIVOT_BRAKE_MS; }
    }
    if (realLine) lastSeenError = error;

    bool braking = !pivoting && brakeDir != 0 && (long)(millis() - brakeUntil) < 0;
    if (braking) {
        // Brake the spin: rotate against the pivot that just ended
        if (brakeDir < 0) { leftDuty = -LINE_PIVOT_BRAKE_DUTY; rightDuty =  LINE_PIVOT_BRAKE_DUTY; }
        else              { leftDuty =  LINE_PIVOT_BRAKE_DUTY; rightDuty = -LINE_PIVOT_BRAKE_DUTY; }
        lastLineError = error;
    } else if (pivoting) {
        brakeDir = 0;
        if (pivotDir < 0) { leftDuty =  LINE_PIVOT_OUTER; rightDuty = -LINE_PIVOT_INNER; }   // right
        else              { leftDuty = -LINE_PIVOT_INNER; rightDuty =  LINE_PIVOT_OUTER; }   // left
    } else {
        lineIntegral += error;
        lineIntegral = constrain(lineIntegral, -3000, 3000);

        int derivative = error - lastLineError;
        lastLineError  = error;

        float adjustment = (gainKp * error) + (LINE_KI * lineIntegral) + (gainKd * derivative);

        // Slower the further the line is off centre (curves), full speed when centred
        float off  = min(1.0f, abs(error) / (float)slowError);
        float base = baseDuty - (baseDuty - cornerDuty) * off;

        leftDuty  = constrain(base - adjustment, -LINE_MAX_DUTY, LINE_MAX_DUTY);
        rightDuty = constrain(base + adjustment, -LINE_MAX_DUTY, LINE_MAX_DUTY);
    }

    if (driveMotors) setMotors(leftDuty, rightDuty);

    s.position  = position;
    s.error     = error;
    s.leftDuty  = leftDuty;
    s.rightDuty = rightDuty;
    s.lost      = lastLost;
    s.brake     = braking;
    s.pivot     = pivoting;
    return s;
}

LineStep lineFollowStep(bool driveMotors) {
    return lineFollowStepAt(driveMotors, LINE_BASE_DUTY, LINE_CORNER_DUTY, LINE_SLOW_ERROR);
}

// ================================================================
// ODOMETRY / STRAIGHT DRIVE
// ================================================================
static long odoL0 = 0, odoR0 = 0;

static void readEncoders(long &l, long &r) {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        l = leftEncoderCount;
        r = rightEncoderCount;
    }
}

void lineOdoReset() { readEncoders(odoL0, odoR0); }

float lineOdoCm() {
    long l, r;
    readEncoders(l, r);
    return ((l - odoL0) + (r - odoR0)) / 2.0f / TICKS_PER_CM;
}

void lineDriveStraight(int duty) {
    long l, r;
    readEncoders(l, r);
    float steer = constrain(ENC_SYNC_KP * (float)((l - odoL0) - (r - odoR0)), -5.0f, 5.0f);
    int left  = (int)(duty - steer + 0.5f);
    int right = (int)((duty + steer) * RIGHT_DUTY_TRIM + 0.5f);
    setMotors(left, right);
}

// ================================================================
// MARKER CELL
// ================================================================
// Steps of the pattern, in the order they are driven over
enum MarkerStep { M_FLOOR, M_WHITE1, M_BLACK, M_WHITE2, M_FOUND, M_WAIT_BLACK };
static const char *const STEP_NAMES[] = {"floor", "white1", "black", "white2", "FOUND", "wait-black"};

bool markerVerbose = true;
static MarkerStep mStep    = M_FLOOR;
static float      mStartCm = 0.0f;   // where the current band started
static float      mLastCm  = 0.0f;   // last distance passed to markerUpdate
static bool       mFresh   = true;   // after a reset: the next update starts the floor band

static float      mBlackCm  = -1.0f; // where the black square started (-1 = not yet)
static float      mWhite2Cm = -1.0f; // where the second white strip started

void markerReset() { mStep = M_FLOOR; mFresh = true; mBlackCm = -1.0f; mWhite2Cm = -1.0f; }

bool markerBands(float &blackStartCm, float &white2StartCm) {
    blackStartCm  = mBlackCm;
    white2StartCm = mWhite2Cm;
    return mBlackCm >= 0.0f && mWhite2Cm > mBlackCm;
}

const char *markerStepName() { return STEP_NAMES[mStep]; }

MarkerState markerState() {
    if (mStep == M_FOUND) return MARKER_FOUND;
    if (mStep == M_BLACK || mStep == M_WHITE2) return MARKER_STARTED;
    return MARKER_NONE;
}

static void markerGo(MarkerStep next, float cm, const char *why) {
    if (markerVerbose) {
        Serial.print(F("marker: "));
        Serial.print(STEP_NAMES[mStep]);
        Serial.print(' ');
        Serial.print(cm - mStartCm, 1);
        Serial.print(F(" cm -> "));
        Serial.print(STEP_NAMES[next]);
        if (why) { Serial.print(F(" (")); Serial.print(why); Serial.print(')'); }
        Serial.print(F("  @"));                       // where it happened + what the array saw
        Serial.print(cm, 1);
        Serial.print(F(" cm "));
        for (int i = 0; i < NUM_SENSORS; i++) Serial.print(blackFlags[i] ? '#' : '.');
        Serial.println();
    }
    // EEPROM run log: only steps that reach the black square or later (floor / white flicker
    // would fill the log)
    if (mStep == M_BLACK || mStep == M_WHITE2 || next == M_BLACK || next == M_WHITE2 || next == M_FOUND) {
        elog.print(F("mk ")); elog.print(STEP_NAMES[mStep]); elog.print(' ');
        elog.print(cm - mStartCm, 1); elog.print('>'); elog.print(STEP_NAMES[next]);
        if (why) { elog.print(F(" (")); elog.print(why); elog.print(')'); }
        elog.println();
    }
    if (next == M_BLACK)  mBlackCm  = cm;
    if (next == M_WHITE2) mWhite2Cm = cm;
    mStep    = next;
    mStartCm = cm;
}

// Bands are only judged when MARKER_FULL_SENSORS agree; mixed readings (an edge, or the
// robot at an angle) keep the current step.
static float mWhiteAcc = 0.0f, mPrevCm = -1.0f;   // white distance since the last markerWhiteCm()

float markerWhiteCm() { float w = mWhiteAcc; mWhiteAcc = 0.0f; return w; }

MarkerState markerUpdate(float cm) {
    mLastCm = cm;
    if (mFresh) { mStartCm = cm; mFresh = false; }
    lineReadSensors();
    bool  white = lineWhiteCount() >= MARKER_FULL_SENSORS;
    if (white && mPrevCm >= 0.0f && cm > mPrevCm && cm - mPrevCm < 2.0f) mWhiteAcc += cm - mPrevCm;
    mPrevCm = cm;
    bool  black = lineBlackCount() >= MARKER_FULL_SENSORS;
    float len   = cm - mStartCm;

    switch (mStep) {
        case M_WAIT_BLACK:   // a long white area (not a strip): wait for black floor again
            if (black) markerGo(M_FLOOR, cm, nullptr);
            break;
        case M_FLOOR:
            if (white) markerGo(M_WHITE1, cm, nullptr);
            break;
        case M_WHITE1:
            if (black) {
                if (len >= MARKER_W_MIN_CM && len <= MARKER_W_MAX_CM) markerGo(M_BLACK, cm, nullptr);
                else markerGo(M_FLOOR, cm, "strip too short");
            } else if (len > MARKER_W_MAX_CM) {
                markerGo(M_WAIT_BLACK, cm, "white too long");
            }
            break;
        case M_BLACK:
            if (white) {
                if (len >= MARKER_B_MIN_CM && len <= MARKER_B_MAX_CM) markerGo(M_WHITE2, cm, nullptr);
                else markerGo(M_WHITE1, cm, "black too short, new strip?");
            } else if (len > MARKER_B_MAX_CM) {
                markerGo(M_FLOOR, cm, "black too long = floor");
            }
            break;
        case M_WHITE2:
            if (len >= MARKER_W2_CONFIRM_CM) markerGo(M_FOUND, cm, nullptr);
            else if (black) markerGo(M_FLOOR, cm, "strip too short");
            break;
        case M_FOUND:
            break;
    }
    return markerState();
}

// ================================================================
// SKEW FROM THE MARKER EDGES (outer sensors 0 = right, 7 = left)
// ================================================================
// The robot turned right by a: the left end of the array (sensor 7) is W*sin(a) further along,
// so it crosses each edge first. d0 - d7 = W * tan(a).
#define SKEW_EDGES 8
struct EdgeLog {
    float   cm[SKEW_EDGES];
    bool    toBlack[SKEW_EDGES];
    uint8_t n;
    bool    state;      // debounced colour (true = black)
    bool    pending;    // colour differs from state, waiting for SKEW_DEBOUNCE_CM
    float   pendingCm;
};
static EdgeLog edgeLog[3];   // [0] sensor 0, [1] sensor 7, [2] sensor 1 (fallback for sensor 0)
static const uint8_t EDGE_SENSOR[3] = {0, NUM_SENSORS - 1, 1};

void skewReset() {
    for (uint8_t k = 0; k < 3; k++) {
        edgeLog[k].n       = 0;
        edgeLog[k].state   = blackFlags[EDGE_SENSOR[k]];
        edgeLog[k].pending = false;
    }
}

void skewUpdate(float cm) {
    for (uint8_t k = 0; k < 3; k++) {
        EdgeLog &e = edgeLog[k];
        bool black = blackFlags[EDGE_SENSOR[k]];
        if (black == e.state) { e.pending = false; continue; }
        if (!e.pending) { e.pending = true; e.pendingCm = cm; continue; }
        if (cm - e.pendingCm < SKEW_DEBOUNCE_CM) continue;
        if (e.n < SKEW_EDGES) {                 // the edge is where the change started
            e.cm[e.n]      = e.pendingCm;
            e.toBlack[e.n] = black;
            e.n++;
        }
        e.state   = black;
        e.pending = false;
    }
}

// Skew from the right sensor log rk (0 = sensor 0, 2 = sensor 1) paired with sensor 7.
// width = distance between the two sensors.
static bool skewFromPair(uint8_t rk, float width, float &deg, bool print) {
    float   ang[SKEW_EDGES];
    float   at[SKEW_EDGES];
    bool    toBlk[SKEW_EDGES];
    uint8_t n = 0;
    bool    used[SKEW_EDGES] = {false};
    const EdgeLog &r = edgeLog[rk], &l = edgeLog[1];
    uint8_t rs = EDGE_SENSOR[rk];
    for (uint8_t i = 0; i < r.n; i++) {
        int   best = -1;
        float bestD = SKEW_MATCH_CM;
        for (uint8_t j = 0; j < l.n; j++) {
            if (used[j] || l.toBlack[j] != r.toBlack[i]) continue;
            float d = fabs(r.cm[i] - l.cm[j]);
            if (d < bestD) { bestD = d; best = j; }
        }
        if (best < 0) continue;
        used[best] = true;
        ang[n]   = atan2(r.cm[i] - l.cm[best], width) * 180.0f / PI;
        at[n]    = r.cm[i];
        toBlk[n] = r.toBlack[i];
        if (print) {
            Serial.print(F("skew: edge to "));  Serial.print(toBlk[n] ? "black" : "white");
            Serial.print(F(" s")); Serial.print(rs); Serial.print('@'); Serial.print(r.cm[i], 2);
            Serial.print(F(" s7@"));            Serial.print(l.cm[best], 2);
            Serial.print(F(" -> "));            Serial.print(ang[n], 1); Serial.println(F(" deg"));
        }
        n++;
    }
    // Use only the black square: its entry edge (to black) and its exit edge (the next edge to
    // white). One of each kind, so the sensor bias still cancels. The floor -> first white strip
    // edge is not used: sensor 0 reads the black floor near its threshold and flickers there
    // (2026-12-07, 5 runs: that edge gave -11..-25 deg, the square edges -0.7..-5.2).
    int8_t iB = -1, iW = -1;
    for (int8_t i = n - 1; i >= 0; i--) {          // last to-black edge that has a to-white after it
        if (!toBlk[i]) continue;
        for (uint8_t k = i + 1; k < n; k++)
            if (!toBlk[k] && at[k] > at[i]) { iW = k; break; }
        if (iW >= 0) { iB = i; break; }
    }
    if (iB < 0) {
        if (print) {
            Serial.print(F("skew: black square edges not seen by s")); Serial.print(rs);
            Serial.println(F(" and s7"));
        }
        return false;
    }
    float b = ang[iB], w = ang[iW];
    deg = (w + b) / 2.0f;
    if (!print) return true;
    Serial.print(F("skew: s")); Serial.print(rs); Serial.print(F("/s7 black square entry ")); Serial.print(b, 1);
    Serial.print(F(", exit "));                   Serial.print(w, 1);
    Serial.print(F(" -> sensor bias "));          Serial.print((b - w) / 2.0f * width * PI / 180.0f, 2);
    Serial.println(F(" cm cancelled"));
    return true;
}

bool skewMeasure(float &deg, uint8_t &edges, bool print) {
    // Every edge each logged sensor saw (to diagnose a sensor that never changes colour)
    for (uint8_t k = 0; k < 3 && print; k++) {
        Serial.print(F("skew: s")); Serial.print(EDGE_SENSOR[k]); Serial.print(F(" edges"));
        for (uint8_t i = 0; i < edgeLog[k].n; i++) {
            Serial.print(' ');
            Serial.print(edgeLog[k].toBlack[i] ? 'B' : 'W');
            Serial.print('@');
            Serial.print(edgeLog[k].cm[i], 2);
        }
        Serial.println();
    }
    edges = 2;
    if (skewFromPair(0, IR_ARRAY_WIDTH_CM, deg, print)) return true;
    // Sensor 0 often reads the black floor as white and misses the square (run 2026-12-07 14:27,
    // 1 of 4). Sensor 1 is the next one in, 6/7 of the array width from sensor 7.
    if (skewFromPair(2, IR_ARRAY_WIDTH_CM * (NUM_SENSORS - 2) / (NUM_SENSORS - 1), deg, print)) return true;
    edges = 0;
    if (print) Serial.println(F("skew: not trusted"));
    return false;
}

// ================================================================
// LINE MODE
// ================================================================
// A line under the array: some sensors on the line, the rest on the background.
static bool linePatternNow() {
    uint8_t onLine = LINE_IS_WHITE ? lineWhiteCount() : lineBlackCount();
    return onLine >= 1 && onLine <= 4;
}

const char *lineModeResultName(LineModeResult r) {
    switch (r) {
        case LINE_DONE_END:  return "end special cell found, stopped on its 2nd white strip";
        case LINE_END_NO_MARKER: return "line ended but no end special cell found";
        case LINE_DONE_LOST: return "line lost";
        case LINE_NOT_FOUND: return "no line found";
        case LINE_NO_MARKER: return "marker pattern not completed";
        default:             return "aborted";
    }
}

// End of the line: black area seen. Slow down, drive straight (encoders keep it straight; the
// PID would pivot on the all-white strips) and stop as soon as the end special cell's second
// white strip is confirmed (MARKER_W2_CONFIRM_CM into it), then roll on without stopping until
// the wheel axle is on the cell centre (middle of the black square).
static LineModeResult finishEndMarker(bool (*abortCheck)()) {
    Serial.println(F("LINE MODE: end of the line - slowing down, looking for the end special cell"));
    lineOdoReset();
    markerReset();
    lineReadSensors();
    skewReset();
    while (true) {
        if (abortCheck && abortCheck()) { stopMotors(); return LINE_ABORTED; }
        float cm = lineOdoCm();
        MarkerState m = markerUpdate(cm);
        skewUpdate(cm);
        if (m == MARKER_FOUND) {
            float blackCm, white2Cm;
            if (markerBands(blackCm, white2Cm)) {
                // where the IR array is when the axle is on the centre (same cm scale)
                float target = (blackCm + white2Cm) / 2.0f + MARKER_CENTRE_OFFSET_CM + IR_ARRAY_AHEAD_CM;
                if (target - cm <= END_CENTRE_MAX_CM) {
                    while (cm < target) {
                        if (abortCheck && abortCheck()) { stopMotors(); return LINE_ABORTED; }
                        lineDriveStraight(LINE_END_DUTY);
                        delay(3);
                        cm = lineOdoCm();
                        lineReadSensors();
                        skewUpdate(cm);
                    }
                }
            }
            stopMotors();
            ledSignal();                   // end special cell (line -> 9x9)
            Serial.print(F("LINE MODE: end special cell found, stopped "));
            Serial.print(cm, 1);
            Serial.println(F(" cm after the end of the line"));
            return LINE_DONE_END;
        }
        if (cm > LINE_END_MARKER_MAX_CM) {
            stopMotors();
            Serial.println(F("LINE MODE: no end special cell found - stopped"));
            return LINE_END_NO_MARKER;
        }
        lineDriveStraight(LINE_END_DUTY);
        delay(3);
    }
}

// ================================================================
// LINE TRACE (build flag -DLINE_TRACE=1, env:mission_line): one sample of the follower every
// LINE_TRACE_MS, kept in RAM while following (the EEPROM is far too slow to write live) and
// written to the run log by lineTraceSave() once the robot has stopped.
// ================================================================
#ifndef LINE_TRACE
#define LINE_TRACE 0
#endif
#if LINE_TRACE
#ifndef LINE_TRACE_MS
#define LINE_TRACE_MS 50          // sample period (ms): 160 samples = the last 8 s of following
#endif
#ifndef LINE_TRACE_N
#define LINE_TRACE_N 160          // RAM: 7 bytes each. Text in the log: ~15 bytes each
#endif
struct TraceRec {
    uint16_t cm;                  // distance followed (cm)
    uint16_t pos;                 // line position 0..7000
    int8_t   l, r;                // duty % sent to the motors
    uint8_t  info;                // bits 0-3 black sensor count, 4 lost, 5 pivot, 6 brake
};
static TraceRec      trBuf[LINE_TRACE_N];
static uint16_t      trCount = 0;           // samples taken (ring buffer: the last LINE_TRACE_N kept)
static unsigned long trT0 = 0, trNext = 0, trMs = 0;
static unsigned long trLoops = 0, trLastUs = 0, trMaxGapUs = 0;
static float         trCm = 0.0f;
static LineModeResult trResult = LINE_ABORTED;
static bool          trDone = false;

static void traceBegin() {
    trCount = 0; trLoops = 0; trMaxGapUs = 0; trDone = false;
    trT0 = millis(); trNext = trT0; trLastUs = micros();
}

static void traceAdd(const LineStep &s, float cm) {
    unsigned long us = micros();
    if (trLoops > 0 && us - trLastUs > trMaxGapUs) trMaxGapUs = us - trLastUs;
    trLastUs = us;
    trLoops++;
    unsigned long now = millis();
    if ((long)(now - trNext) < 0) return;
    trNext += LINE_TRACE_MS;
    if ((long)(now - trNext) >= 0) trNext = now + LINE_TRACE_MS;   // fell behind: no burst
    TraceRec &t = trBuf[trCount % LINE_TRACE_N];
    t.cm   = (uint16_t)max(0.0f, cm + 0.5f);
    t.pos  = (uint16_t)constrain(s.position, 0, 7000);
    t.l    = (int8_t)constrain((int)lroundf(s.leftDuty), -100, 100);
    t.r    = (int8_t)constrain((int)lroundf(s.rightDuty), -100, 100);
    t.info = (uint8_t)(min(blackCount, (uint8_t)15) | (s.lost ? 0x10 : 0) | (s.pivot ? 0x20 : 0) | (s.brake ? 0x40 : 0));
    trCount++;
}

static void traceEnd(float cm, LineModeResult r) {
    trMs = millis() - trT0; trCm = cm; trResult = r; trDone = true;
}

static void traceRec(Print &out, const TraceRec &t) {
    out.print(t.cm); out.print(',');
    out.print(t.pos / 10); out.print(',');
    out.print(t.l); out.print(',');
    out.print(t.r); out.print(',');
    out.print(t.info & 0x0F);
    if (t.info & 0x20)      out.print('P');
    else if (t.info & 0x40) out.print('B');
    else if (t.info & 0x10) out.print('X');
}

bool lineTraceSave(Print &out) {
    if (!trDone) return false;
    out.print(F("LINE SET base ")); out.print(LINE_BASE_DUTY, 1);
    out.print(F(" corner ")); out.print(LINE_CORNER_DUTY, 1);
    out.print(F(" slowErr ")); out.print(LINE_SLOW_ERROR);
    out.print(F(" max ")); out.print(LINE_MAX_DUTY, 1);
    out.print(F(" kp ")); out.print(LINE_KP, 4);
    out.print(F(" ki ")); out.print(LINE_KI, 4);
    out.print(F(" kd ")); out.print(LINE_KD, 4);
    out.print(F(" exp ")); out.println(LINE_SENSOR_EXPONENT, 1);
    out.print(F("LINE SET pivot ")); out.print(LINE_PIVOT_OUTER, 0); out.print('/'); out.print(LINE_PIVOT_INNER, 0);
    out.print(F(" exitErr ")); out.print(LINE_PIVOT_EXIT_ERROR);
    out.print(F(" brake ")); out.print(LINE_PIVOT_BRAKE_MS); out.print(F("ms/")); out.print(LINE_PIVOT_BRAKE_DUTY, 0);
    out.print(F(" lostSum ")); out.print(LINE_LOST_SUM);
    out.print(F(" lostMs ")); out.println(LINE_LOST_MS);
    float s = trMs / 1000.0f;
    out.print(F("LINE STATS followed ")); out.print(trCm, 1); out.print(F(" cm in ")); out.print(trMs);
    out.print(F(" ms = ")); out.print(s > 0 ? trCm / s : 0.0f, 1); out.print(F(" cm/s, loops "));
    out.print(trLoops); out.print(F(", avg loop ")); out.print(trLoops ? trMs / (float)trLoops : 0.0f, 1);
    out.print(F(" ms, max loop ")); out.print(trMaxGapUs / 1000.0f, 1); out.print(F(" ms, "));
    out.println(lineModeResultName(trResult));

    // the newest samples that fit in the log (the oldest are dropped first)
    uint16_t n     = min(trCount, (uint16_t)LINE_TRACE_N);
    uint16_t first = trCount - n;                 // sample number of the oldest one kept
    if (&out == &elog) {
        uint16_t freeB = elogFree();
        uint16_t fit = freeB > 120 ? (freeB - 120) / 17 : 0;   // ~16.5 bytes a sample, margin for the end line
        if (fit < n) { first += n - fit; n = fit; }
    }
    out.print(F("LINE TRACE every ")); out.print(LINE_TRACE_MS); out.print(F(" ms, "));
    out.print(n); out.print(F(" samples from t=")); out.print((unsigned long)first * LINE_TRACE_MS);
    out.println(F(" ms; cm,pos/10,L,R,black[P pivot|B brake|X lost]"));
    for (uint16_t i = 0; i < n; i++) {
        traceRec(out, trBuf[(first + i) % LINE_TRACE_N]);
        out.print((i % 8 == 7 || i == n - 1) ? '\n' : ' ');
    }
    out.println(F("LINE TRACE END"));
    return true;
}
#else
static inline void traceBegin() {}
static inline void traceAdd(const LineStep &, float) {}
static inline void traceEnd(float, LineModeResult) {}
bool lineTraceSave(Print &) { return false; }
#endif

LineModeResult runLineMode(bool finishMarker, bool (*abortCheck)()) {
    LineModeResult result;

    // 0) A move may have stopped in the middle of the pattern: finish it first
    if (finishMarker && markerState() != MARKER_FOUND) {
        Serial.print(F("LINE MODE: finishing the marker pattern (at "));
        Serial.print(markerStepName());
        Serial.println(F(")"));
        float base = mLastCm;
        lineOdoReset();
        while (true) {
            if (abortCheck && abortCheck()) { stopMotors(); return LINE_ABORTED; }
            float cm = lineOdoCm();
            MarkerState m = markerUpdate(base + cm);
            if (m == MARKER_FOUND) break;
            if (m == MARKER_NONE || cm > MARKER_FINISH_MAX_CM) {
                stopMotors();
                Serial.println(F("LINE MODE: not the special cell, back to the maze"));
                elog.println(F("line: marker not completed - not the special cell"));
                return LINE_NO_MARKER;
            }
            lineDriveStraight(LINE_SEARCH_DUTY);
            delay(5);
        }
    }

    // 1) Drive straight (over the rest of the white strip and the small black part)
    //    until the line pattern has lasted LINE_FOUND_CM
    Serial.println(F("LINE MODE: searching for the line"));
    lineReadSensors();                        // run log: what the array sees here (white ~730, black ~1017)
    elog.print(F("ir raw"));
    for (int i = 0; i < NUM_SENSORS; i++) { elog.print(' '); elog.print(rawSensors[i]); }
    elog.println();
    lineOdoReset();
    float patternStart = -1.0f;
    while (true) {
        if (abortCheck && abortCheck()) { stopMotors(); return LINE_ABORTED; }
        float cm = lineOdoCm();
        if (cm > LINE_SEARCH_MAX_CM) { stopMotors(); Serial.println(F("LINE MODE: no line found")); elog.print(F("line: NOT FOUND, ir raw"));
            for (int i = 0; i < NUM_SENSORS; i++) { elog.print(' '); elog.print(rawSensors[i]); }
            elog.println(); return LINE_NOT_FOUND; }

        lineReadSensors();
        if (linePatternNow()) {
            if (patternStart < 0) patternStart = cm;
            if (cm - patternStart >= LINE_FOUND_CM) break;
        } else {
            patternStart = -1.0f;
        }
        lineDriveStraight(LINE_SEARCH_DUTY);
        delay(5);
    }
    Serial.print(F("LINE MODE: line found after "));
    Serial.print(lineOdoCm(), 1);
    Serial.println(F(" cm, following"));
    elog.print(F("line found after ")); elog.print(lineOdoCm(), 1); elog.println(F(" cm"));

    // 2) Follow it until the black area at its end, or the line is lost
    lineReset();
    lineOdoReset();
    float endStart = -1.0f;
    unsigned long lostSince = 0;
    unsigned long lastPrint = 0;
    traceBegin();
    while (true) {
        if (abortCheck && abortCheck()) { result = LINE_ABORTED; break; }

        LineStep s = lineFollowStep(true);
        float cm = lineOdoCm();
        traceAdd(s, cm);

        // Black floor = (almost) all sensors black AND even readings. The line section's
        // background can read grey (870-940, 'black' by the midpoint) but the line on it
        // still stands out (~980-1000), so the contrast stays high there.
        // Ignored for the first LINE_MIN_FOLLOW_CM: on the ramp at the start of the line section
        // the IR array is lifted off the surface and every sensor reads dark and even.
        if (cm >= LINE_MIN_FOLLOW_CM &&
            lineBlackCount() >= LINE_END_SENSORS && lineContrast() < LINE_END_MAX_CONTRAST) {
            if (endStart < 0) endStart = cm;
            if (cm - endStart >= LINE_END_ZONE_CM) { result = LINE_DONE_END; break; }
        } else {
            endStart = -1.0f;
        }

        if (s.lost || s.pivot) {   // the whole pivot counts (grey readings can look 'not lost')
            if (lostSince == 0) lostSince = millis();
            if (millis() - lostSince > LINE_LOST_MS) { result = LINE_DONE_LOST; break; }
        } else {
            lostSince = 0;
        }

        if (millis() - lastPrint >= 50) {
            lastPrint = millis();
            Serial.print(F("line cm=")); Serial.print(cm, 1);
            Serial.print(F(" pos="));    Serial.print(s.position);
            Serial.print(F(" L="));      Serial.print(s.leftDuty, 1);
            Serial.print(F(" R="));      Serial.print(s.rightDuty, 1);
            Serial.print(F(" black="));  Serial.print(lineBlackCount());
            Serial.print(F(" c="));      Serial.print(lineContrast());
            if (s.pivot) Serial.print(F(" PIVOT"));
            if (s.brake) Serial.print(F(" BRAKE"));
            Serial.print(' ');
            for (int i = 0; i < NUM_SENSORS; i++) Serial.print(blackFlags[i] ? '#' : '.');
            Serial.println();
        }
        delay(5);
    }
    float followedCm = lineOdoCm();
    if (result != LINE_DONE_END) stopMotors();
    traceEnd(followedCm, result);
    Serial.print(F("LINE MODE: following ended after "));
    Serial.print(followedCm, 1);
    Serial.println(F(" cm"));
    elog.print(F("line followed ")); elog.print(followedCm, 1); elog.print(F(" cm, "));
    elog.println(lineModeResultName(result));

    // 3) End special cell: no stop in between, the straight drive takes over at once
    if (result == LINE_DONE_END) result = finishEndMarker(abortCheck);
    stopMotors();
    Serial.print(F("LINE MODE: "));
    Serial.println(lineModeResultName(result));
    return result;
}

// ================================================================
// QUICK LINE MODE (mission_run DIP setting 9 only; nothing above uses any of this)
// ================================================================
// Separate copies of finishEndMarker() and runLineMode() with the QUICK extras, so the std line
// mode stays as it was: own speeds (LineTuning), a fast approach to the line over the saved
// distance, a brake zone from the saved line length, the gyro running over the end special cell,
// and a phase timer.
#define PHASE_MAX 14
static const __FlashStringHelper *phaseName[PHASE_MAX];
static unsigned long phaseAt[PHASE_MAX];   // ms since phaseBegin() at the end of each phase
static uint8_t       phaseCount = 0;
static unsigned long phaseT0    = 0;

void phaseBegin() { phaseCount = 0; phaseT0 = millis(); }

void phaseMark(const __FlashStringHelper *name) {
    unsigned long t    = millis() - phaseT0;
    unsigned long prev = phaseCount ? phaseAt[phaseCount - 1] : 0;
    if (phaseCount < PHASE_MAX) { phaseName[phaseCount] = name; phaseAt[phaseCount] = t; phaseCount++; }
    Serial.print(F("TIME ")); Serial.print(name);
    Serial.print(F(" +")); Serial.print(t - prev);
    Serial.print(F(" ms (")); Serial.print(t); Serial.println(F(" ms)"));
}

void phasePrint(Print &out) {
    out.print(F("times ms:"));
    unsigned long prev = 0;
    for (uint8_t i = 0; i < phaseCount; i++) {
        out.print(' '); out.print(phaseName[i]); out.print(' '); out.print(phaseAt[i] - prev);
        prev = phaseAt[i];
    }
    out.print(F(" total ")); out.println(prev);
}

static float lastLineFoundCm = -1.0f;
static float lastFollowedCm  = -1.0f;
float lineSearchFoundCm() { return lastLineFoundCm; }
float lineFollowedCm()    { return lastFollowedCm; }

static LineModeResult finishEndMarkerQuick(const LineTuning &T) {
    Serial.println(F("LINE MODE: end of the line - slowing down, looking for the end special cell"));
    lineOdoReset();
    markerReset();
    lineReadSensors();
    skewReset();
    if (T.endStart) T.endStart();
    while (true) {
        if (T.endTick) T.endTick();
        float cm = lineOdoCm();
        MarkerState m = markerUpdate(cm);
        skewUpdate(cm);
        if (m == MARKER_FOUND) {
            ledSignal();                            // end special cell (line -> 9x9)
            if (T.handover) return LINE_DONE_END;   // motors still running: the caller takes over
            phaseMark(F("endcell"));
            float blackCm, white2Cm;
            if (markerBands(blackCm, white2Cm)) {
                float target = (blackCm + white2Cm) / 2.0f + MARKER_CENTRE_OFFSET_CM + IR_ARRAY_AHEAD_CM;
                if (target - cm <= END_CENTRE_MAX_CM) {
                    while (cm < target) {
                        if (T.endTick) T.endTick();
                        bool slow = T.endSlowCm > 0.0f && target - cm < T.endSlowCm;
                        lineDriveStraight((int)((slow ? T.endSlowDuty : T.endDuty) + 0.5f));
                        delay(3);
                        cm = lineOdoCm();
                        lineReadSensors();
                        skewUpdate(cm);
                    }
                }
            }
            stopMotors();
            phaseMark(F("roll"));
            Serial.print(F("LINE MODE: end special cell found, stopped "));
            Serial.print(cm, 1);
            Serial.println(F(" cm after the end of the line"));
            return LINE_DONE_END;
        }
        if (cm > LINE_END_MARKER_MAX_CM) {
            stopMotors();
            Serial.println(F("LINE MODE: no end special cell found - stopped"));
            return LINE_END_NO_MARKER;
        }
        lineDriveStraight((int)(T.endDuty + 0.5f));
        delay(3);
    }
}

// fastCm > 0: the first fastCm of the line search at T.approachDuty (ramped up and down), the
// rest at T.searchDuty; the line check runs the whole time. Always the whole line mode from the
// robot standing on the start special cell facing the line (no marker finishing, no abort check).
LineModeResult runLineModeQuick(float fastCm, const LineTuning &T) {
    LineModeResult result;
    phaseBegin();
    lastLineFoundCm = -1.0f;
    lastFollowedCm  = -1.0f;

    // 1) Drive straight until the line pattern has lasted LINE_FOUND_CM
    Serial.print(F("LINE MODE: searching for the line"));
    if (fastCm > 0.0f) {
        Serial.print(F(", first ")); Serial.print(fastCm, 1);
        Serial.print(F(" cm at duty ")); Serial.print(T.approachDuty, 0);
    }
    Serial.println();
    lineReadSensors();
    elog.print(F("ir raw"));
    for (int i = 0; i < NUM_SENSORS; i++) { elog.print(' '); elog.print(rawSensors[i]); }
    elog.println();
    lineOdoReset();
    float patternStart = -1.0f;
    unsigned long searchStart = millis();
    bool approachDone = fastCm <= 0.0f;
    while (true) {
        float cm = lineOdoCm();
        if (!approachDone && cm >= fastCm) { approachDone = true; phaseMark(F("approach")); }
        if (cm > LINE_SEARCH_MAX_CM) { stopMotors(); Serial.println(F("LINE MODE: no line found")); elog.print(F("line: NOT FOUND, ir raw"));
            for (int i = 0; i < NUM_SENSORS; i++) { elog.print(' '); elog.print(rawSensors[i]); }
            elog.println(); return LINE_NOT_FOUND; }

        lineReadSensors();
        if (linePatternNow()) {
            if (patternStart < 0) patternStart = cm;
            if (cm - patternStart >= LINE_FOUND_CM) break;
        } else {
            patternStart = -1.0f;
        }
        float duty = T.searchDuty;
        if (!approachDone && T.approachDuty > T.searchDuty) {   // ramp up, back down before fastCm
            const float span = T.approachDuty - T.searchDuty;
            float up   = T.searchDuty + span * (millis() - searchStart) / (float)LINE_APPROACH_RAMP_MS;
            float down = T.searchDuty + span * (fastCm - cm) / LINE_APPROACH_DECEL_CM;
            duty = constrain(min(up, down), (float)T.searchDuty, T.approachDuty);
        }
        lineDriveStraight((int)(duty + 0.5f));
        delay(5);
    }
    lastLineFoundCm = patternStart;
    if (!approachDone) phaseMark(F("approach"));   // line seen before the end of the fast part
    phaseMark(F("search"));
    Serial.print(F("LINE MODE: line found after "));
    Serial.print(lineOdoCm(), 1);
    Serial.println(F(" cm, following"));
    elog.print(F("line found after ")); elog.print(lineOdoCm(), 1); elog.println(F(" cm"));

    // 2) Follow it until the black area at its end, or the line is lost
    lineReset();
    lineOdoReset();
    float endStart = -1.0f;
    unsigned long lostSince = 0;
    unsigned long lastPrint = 0;
    while (true) {
        float cm = lineOdoCm();
        // Known line length: the last brakeCm of it at most brakeDuty, so the end of the line is
        // reached slowly. knownLenCm 0: the same speed all the way.
        float base = T.baseDuty;
        if (T.knownLenCm > 0.0f && cm > T.knownLenCm - T.brakeCm) base = min(base, T.brakeDuty);
        LineStep s = lineFollowStepAt(true, base, min(T.cornerDuty, base), T.slowError);
        cm = lineOdoCm();

        if (cm >= LINE_MIN_FOLLOW_CM &&
            lineBlackCount() >= LINE_END_SENSORS && lineContrast() < LINE_END_MAX_CONTRAST) {
            if (endStart < 0) endStart = cm;
            if (cm - endStart >= LINE_END_ZONE_CM) { result = LINE_DONE_END; break; }
        } else {
            endStart = -1.0f;
        }

        if (s.lost || s.pivot) {
            if (lostSince == 0) lostSince = millis();
            if (millis() - lostSince > LINE_LOST_MS) { result = LINE_DONE_LOST; break; }
        } else {
            lostSince = 0;
        }

        if (millis() - lastPrint >= 50) {
            lastPrint = millis();
            Serial.print(F("line cm=")); Serial.print(cm, 1);
            Serial.print(F(" pos="));    Serial.print(s.position);
            Serial.print(F(" L="));      Serial.print(s.leftDuty, 1);
            Serial.print(F(" R="));      Serial.print(s.rightDuty, 1);
            Serial.print(F(" black="));  Serial.print(lineBlackCount());
            Serial.print(F(" c="));      Serial.print(lineContrast());
            if (s.pivot) Serial.print(F(" PIVOT"));
            if (s.brake) Serial.print(F(" BRAKE"));
            Serial.print(' ');
            for (int i = 0; i < NUM_SENSORS; i++) Serial.print(blackFlags[i] ? '#' : '.');
            Serial.println();
        }
        delay(5);
    }
    float followedCm = lineOdoCm();
    if (result == LINE_DONE_END) lastFollowedCm = followedCm;
    else stopMotors();
    phaseMark(F("follow"));
    Serial.print(F("LINE MODE: following ended after "));
    Serial.print(followedCm, 1);
    Serial.println(F(" cm"));
    elog.print(F("line followed ")); elog.print(followedCm, 1); elog.print(F(" cm, "));
    elog.println(lineModeResultName(result));

    // 3) End special cell
    if (result == LINE_DONE_END) result = finishEndMarkerQuick(T);
    if (result == LINE_DONE_END && T.handover) return result;   // rolling: no stop, no print
    stopMotors();
    Serial.print(F("LINE MODE: "));
    Serial.println(lineModeResultName(result));
    return result;
}
