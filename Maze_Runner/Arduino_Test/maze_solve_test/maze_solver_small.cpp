#include <Arduino.h>
#include <util/atomic.h>
#include "config.h"
#include "Ultrasonic.h"
#include "MotorDriver.h"
#include "globals.h"
#include "Gyro.h"
#include "LineFollower.h"

// 1 = watch the IR array during moves for the special cell (white strip / black square /
// white strip). When found, the move stops and line mode runs. Test first with env:line_mode_test.
#ifndef LINE_MODE
#define LINE_MODE 0
#endif
// 1 = map the real maze with the Maze library instead of wall following (env:maze_explore).
// The robot starts in the bottom-left cell facing North: the maze lies ahead and to the right.
#ifndef MAZE_EXPLORE
#define MAZE_EXPLORE 1
#endif
#ifndef MAZE_SIZE
#define MAZE_SIZE 4                          // cells per side (max 9)
#endif
#ifndef MAZE_GOAL
#define MAZE_GOAL (MAZE_SIZE * MAZE_SIZE - 1)   // cell index, default top-right
#endif
#include "Maze.h"
#include "MazeSolve.h"
#include "MazePrint.h"

bool  lineModePending = false;
float mazeOdoCm       = 0.0f;   // distance driven in straight moves, kept across cells

// ================================================================
// CONSTANTS
// ================================================================
const long TARGET_TICKS_FWD = (long)TICKS_PER_CELL_25CM;

#ifndef LOG_MOVE
#define LOG_MOVE 0         // 0 = off, 1 = text lines for the log file, 2 = Teleplot graph lines
#endif
#define AUTOTUNE_WALLS 0   // 1 = run the wall-centring autotune in a straight corridor instead of solving
#define TUNE_START_SET 0   // first set to run (0-11): use it to continue after a crash
#define TUNE_MOVES 4       // cells to drive each way (the end wall stops it early if the corridor is shorter)

// ---- Straight-line tuning stages (guide: Doc/straight_tuning.md) ----
// Set from platformio.ini (env tune1_distance ... tune4_walls) or change the default here.
// 0 = normal maze run
// 1 = distance only: no steering at all, measure the distance with a tape
// 2 = encoders only: keep the left and right tick counts equal (ENC_SYNC_KP)
// 3 = gyro only: hold the start heading (HEADING_KP, HEADING_KD), side walls ignored
// 4 = gyro + side walls: the same steering as the maze run, in a straight corridor
// In stages 1-4 every run starts with the hand signal and drives TUNE_CELLS cells.
#ifndef TUNE_STAGE
#define TUNE_STAGE 0
#endif
#ifndef TUNE_CELLS
#define TUNE_CELLS 1
#endif
#define STEER_WALLS (TUNE_STAGE == 0 || TUNE_STAGE == 4)
#define STEER_GYRO  (TUNE_STAGE == 0 || TUNE_STAGE == 3 || TUNE_STAGE == 4)
#define STEER_ENC   (TUNE_STAGE == 2)

// Normal maze runs: after each move, fix the gyro heading from the angle of the side walls.
// Off in the tuning stages and the autotune so their measurements stay comparable.
// Can be switched off with -DHEADING_FROM_WALLS=0.
#ifndef HEADING_FROM_WALLS
#define HEADING_FROM_WALLS (TUNE_STAGE == 0 && !AUTOTUNE_WALLS)
#endif

// 1 = at dead ends (and at the start): turn, back gently into the wall to square up,
// reset the gyro, drive to the cell centre. TOUCHES THE WALL. Measure BUMP_TO_CENTER_CM first.
#ifndef DEADEND_SQUARE
#define DEADEND_SQUARE 0
#endif
// 1 = no-touch centring: at dead ends (and at the start) the front sensor is used on two
// walls in turn - the wall ahead fixes the forward position, a side wall the sideways one.
// The heading is not reset (that needs contact or a second front sensor).
#ifndef DEADEND_CENTER
#define DEADEND_CENTER 0
#endif
// 1 = bump test (touches), 2 = no-touch centring test. Robot in a dead end, facing out.
#ifndef DEADEND_TEST
#define DEADEND_TEST 0
#endif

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

bool          started = false;
unsigned long t0      = 0;

// turn speed, max duty inside globals.h

// ================================================================
// GLOBAL VARIABLES
// ================================================================
float eprevL = 0, eintegralL = 0;
float eprevR = 0, eintegralR = 0;
long  prevT = 0;

//moveforwardPID parameters
const float kpL = 4.0f, kdL = 0.0f, kiL = 0.0f;
const float kpR = 4.5f, kdR = 0.0f, kiR = 0.0f;

float frontDist, leftDist, rightDist;

enum RelativeDir { REL_LEFT = -1, REL_FRONT = 0, REL_RIGHT = 1, REL_DEAD = 99 };

// ================================================================
// PROTOTYPES
// ================================================================
void leftEncoderISR();
void rightEncoderISR();
void setPWM(uint8_t pin, uint32_t freq, uint8_t dutyCycle);
void setMotors(int leftDuty, int rightDuty);
void stopMotors();
void resetEncoders();
void moveForwardPID();
void turnDegrees(float degrees);
void turnLeft();
void turnRight();
void turnAround();

float readUltrasonic(int trigPin, int echoPin);
void  readAllSensors();
bool  isPathClearFront();
bool  isWallOnRight();
bool  isWallOnLeft();
void  navigateStep();

RelativeDir findNextUnvisitedNeighbor() {
    bool leftWall  = isWallOnLeft();
    bool rightWall = isWallOnRight();
    bool frontOpen = isPathClearFront();

// 1st Priority: Turn left if there is an opening on the left
    if (!leftWall) {
        return REL_LEFT;
    }
    
    // 2nd Priority: Move forward if front is open (hug the left wall)
    if (frontOpen) {
        return REL_FRONT;
    }

    // 3rd Priority: Turn right only if left AND front are blocked
    if (!rightWall) {
        return REL_RIGHT;
    }

    // 4th Priority: U-Turn at dead ends
    return REL_DEAD;
}

// Drives slowly forward/back until the front reading equals target.
// FRONT_TARGET_CM keeps a small safety gap; FRONT_CENTER_CM puts the axle exactly on the centre.
void alignToFrontWall(float target = FRONT_TARGET_CM) {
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

float headingRef = 0.0f;   // absolute heading target (deg, multiple of 90, right = +)

// Turns so the heading lands on an exact multiple of 90 degrees (no drift build-up).
void turnBy(float delta) {
    if (LINE_MODE) markerReset();   // a new direction: start the pattern again
    currentHeading = (currentHeading + 4 + (int)(delta / 90.0f)) % 4;
    if (!gyroReady()) {
        turnDegrees(delta);
        return;
    }
    headingRef += delta;
    turnDegrees(headingRef - gyroYaw());
}

void navigateStep() {
    // Special cell found (or the last move ended in the middle of its pattern)
    if (LINE_MODE && (lineModePending || markerState() == MARKER_STARTED)) {
        lineModePending = false;
        Serial.println("Special cell -> line mode");
        LineModeResult r = runLineMode(true);
        markerReset();
        Serial.print("Line mode done: ");
        Serial.println(lineModeResultName(r));
        // TODO: after the line section the robot is not on a cell centre / 90 deg heading.
        // Re-align (front wall / gyro headingRef) here before maze solving continues.
    }

    if (gyroReady()) gyroCalibrate(100);   // robot is still: refresh the gyro bias
    readAllSensors();

    if (frontDist < FRONT_WALL_CM) {       // wall ahead: move to the exact cell centre first
        alignToFrontWall();
        readAllSensors();
    }

// --- ADD THIS SERIAL PRINT BLOCK HERE ---
    Serial.println("----------------------------------------");
    Serial.print("Sensors -> L: ");
    Serial.print(leftDist);
    Serial.print(" cm | F: ");
    Serial.print(frontDist);
    Serial.print(" cm | R: ");
    Serial.print(rightDist);
    Serial.println(" cm");
    Serial.println("----------------------------------------");
    // ----------------------------------------

    RelativeDir nextDir = findNextUnvisitedNeighbor();

    if (nextDir == REL_DEAD) {
        Serial.println("Dead end -> turn around");
        turnBy(180.0f);
        return;
    }

    if (nextDir == REL_LEFT) {
        Serial.println("Turning left");
        turnBy(-90.0f);
        moveForwardPID();
        return;
    }

    if (nextDir == REL_RIGHT) {
        Serial.println("Turning right");
        turnBy(90.0f);
        moveForwardPID();
        return;
    }

    Serial.println("Moving forward");
    moveForwardPID();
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

// Centring gains (variables so the autotune can change them)
float wallYawGain = WALL_YAW_GAIN;
float maxWallYaw  = MAX_WALL_YAW;
float headingKp   = HEADING_KP;

// Centring statistics collected during moves (used by the autotune)
float statSumErr2 = 0.0f;   // sum of wall error^2 (cm^2)
float statSumYaw2 = 0.0f;   // sum of heading deviation^2 (deg^2)
int   statN       = 0;
int   statClose   = 0;      // samples with a wall closer than 1 cm

long lastMoveL = 0, lastMoveR = 0;   // encoder counts at the end of the last move
void waitForHandSignal();

float median3(const float *v) {
    float a = v[0], b = v[1], c = v[2];
    if (a > b) { float t = a; a = b; b = t; }
    if (b > c) { float t = b; b = c; c = t; }
    if (a > b) { float t = a; a = b; b = t; }
    return b;
}

// ---- Heading from the side walls ----
// During a move, side distance is fitted against distance driven (least squares). The slope
// gives the robot's real angle to that wall; comparing it with what the gyro said at the same
// moments gives the gyro's heading error, which is then taken out of headingRef.
#define WALL_FIT_MIN_SAMPLES 6
#define WALL_FIT_MIN_SPAN_CM 10.0f   // the wall must be seen over at least this distance
#define WALL_FIT_MAX_ANGLE   12.0f   // a bigger measured angle = bad data, ignored
// Run 2026-11-27: one-wall fits were noisy (errors up to 10 deg, the robot drifted 5 deg
// between dead ends); fits with both walls agreeing were small and consistent (under 1 deg).
#define WALL_FIT_BOTH_ONLY   1       // 1 = correct only when walls on both sides agree
#define WALL_FIT_AGREE_DEG   2.0f    // both walls seen: they must agree this well
#define WALL_FIT_GAIN        0.3f    // take out this fraction of the error each move
#define WALL_FIT_MAX_FIX     2.0f    // max correction per move (deg)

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
WallFit fitL, fitR;
float   headingFixTotal = 0.0f;   // sum of all heading corrections in this run (deg)

// ---- Heading from the centring offset ----
// With walls on both sides, the centring shifts the heading target to pull the robot back to
// the middle. If the gyro's "straight" is off by a few degrees, the robot settles off centre
// and holds that angle for the whole corridor (run 2026-11-30: L=1.0 R=4.9 for whole moves
// at gyro +6; the next open stretch then steered it into a post). The average gyro angle held
// between two walls is that offset, so after the move headingRef moves part of the way to it.
// This is an integral term on the wall error. Switch off with -DHEADING_HOLD_FIX=0.
// 9x9 runs 2026-11-30: both-wall samples alone came too rarely (5 fixes in 25 moves) and
// 2 deg per move was too slow; the robot hugged the right wall. One-wall moves gave the same
// sign and size (-1.5 to -3.6 deg in the same stretch), so they are used too.
#ifndef HEADING_HOLD_FIX
#define HEADING_HOLD_FIX HEADING_FROM_WALLS
#endif
#define HOLD_MIN_SAMPLES 5      // samples needed in one move (about 13 in a full move)
#define HOLD_START_CM    4.0f   // skip the start of the move (still settling after a turn)
#define HOLD_WIDTH_MIN   4.0f   // both walls: L+R must look like a real corridor (centred: about 6)
#define HOLD_WIDTH_MAX   9.0f
#define HOLD_ONE_MIN_CM  0.5f   // one wall: closer than this the reading is not trusted
#define HOLD_MAX_RATE    15.0f  // deg/s: skip samples while the robot is swinging
#define HOLD_GAIN        0.5f   // take out this fraction of the average each move
#define HOLD_MAX_FIX     3.0f   // max correction per move (deg)

#define HOLD_MIN_XVAR    4.0f   // cm^2: samples must spread along the move (about 7 cm) for the slope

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
HoldAcc holdBoth, holdOne;

// Called after a move. true = a correction was made (the wall fit is then skipped).
// Both-wall samples are used if there are enough, otherwise one-wall samples.
bool applyHoldFix() {
    if (!HEADING_HOLD_FIX) return false;
    float gAvg, realDeg;
    bool  both = holdBoth.offset(2.0f, gAvg, realDeg);
    if (!both && !holdOne.offset(1.0f, gAvg, realDeg)) return false;
    float err = gAvg - realDeg;   // what the gyro calls straight vs the corridor
    float fix = constrain(HOLD_GAIN * err, -HOLD_MAX_FIX, HOLD_MAX_FIX);
    headingRef += fix;
    headingFixTotal += fix;
    if (LOG_MOVE) {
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

// Extra steering away from a wall closer than CLOSE_WALL_CM (deg per cm closer). 0 = off.
#ifndef CLOSE_WALL_GAIN
#define CLOSE_WALL_GAIN 3.0f
#endif
#define CLOSE_WALL_CM 1.5f

// Safety: a move that times out or ends far off its heading means the robot is stuck or
// hit something. The map after that is wrong (9x9 run 2026-11-27 went on with a 29 deg error).
#define MOVE_MAX_YAW_DEV 20.0f
bool lastMoveOk = true;

// Called after a move: corrects headingRef so that "straight" matches the walls again.
void applyWallHeadingFix() {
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
            if (LOG_MOVE) {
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
    if (LOG_MOVE) {
        Serial.print(F("hdg fix: gyro error="));  Serial.print(err, 1);
        Serial.print(okL && okR ? F(" (both walls)") : (okL ? F(" (left wall)") : F(" (right wall)")));
        Serial.print(F(" -> ref "));              Serial.print(fix >= 0 ? '+' : '-');
        Serial.print(fabs(fix), 1);               Serial.println(F(" deg"));
    }
}

void moveForwardPID() {
    resetEncoders();
    fitL.clear();
    fitR.clear();
    holdBoth.clear();
    holdOne.clear();

    long targetL = TARGET_TICKS_FWD;
    long targetR = TARGET_TICKS_FWD;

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

    while (!reached) {
        if (millis() - startTime > 4000)
            break;

        // One sensor every 25 ms, in turn, so one sensor cannot hear another's echo
        if (millis() - lastCheck >= 25) {
            lastCheck  = millis();
            sensorTurn = (sensorTurn + 1) % 3;

            if (sensorTurn == 0) {
                float f = readUltrasonic(PIN_ULTRA_FRONT_TRIG, PIN_ULTRA_FRONT_ECHO);
                if (f > 0.1f && f <= FRONT_TARGET_CM + FRONT_SLOW_CM) {   // wall ahead: stop, then creep in
                    Serial.println("Front wall - stop, align slowly");
                    reached = true;
                    stopMotors();
                    break;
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

                // Samples for the wall-angle fit: only real wall readings (under 1 cm the
                // sensor is too close to measure and just reads ~0).
                if (HEADING_FROM_WALLS && gyroReady() && d >= 0.0f) {
                    long lp, rp;
                    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                        lp = leftEncoderCount;
                        rp = rightEncoderCount;
                    }
                    float x = (lp + rp) / 2.0f / TICKS_PER_CM;
                    float g = gyroYaw() - headingRef;
                    if (x > 2.0f) {
                        if (sensorTurn == 1 && l > 1.0f && l < WALL_THRESHOLD) fitL.add(x, l, g);
                        if (sensorTurn == 2 && r > 1.0f && r < WALL_THRESHOLD) fitR.add(x, r, g);
                    }
                }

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

                    if (LOG_MOVE) {
                        Serial.print("edge ");
                        Serial.print(flipL ? "L" : "R");
                        Serial.print(nowWall ? " open->wall at " : " wall->open at ");
                        Serial.print(doneCm, 1);
                        Serial.println(" cm (geometry: 7.2)");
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

                // Heading held along the walls (applyHoldFix after the move)
                if (HEADING_HOLD_FIX && sensorTurn == 2 && gyroReady() &&
                    fabs(gyroRate()) < HOLD_MAX_RATE) {
                    bool  inL = l < WALL_THRESHOLD, inR = r < WALL_THRESHOLD;
                    bool  bothOk = inL && inR && l > 1.0f && r > 1.0f && l + r > HOLD_WIDTH_MIN && l + r < HOLD_WIDTH_MAX;
                    bool  oneOk  = inL != inR && (inL ? l : r) > HOLD_ONE_MIN_CM;
                    long lp, rp;
                    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                        lp = leftEncoderCount;
                        rp = rightEncoderCount;
                    }
                    float x = (lp + rp) / 2.0f / TICKS_PER_CM;
                    if ((bothOk || oneOk) && x > HOLD_START_CM) {
                        float g = gyroYaw() - headingRef;
                        float w = wallError(l, r);   // l - r, or the one-wall form
                        if (bothOk) holdBoth.add(x, w, g);
                        else        holdOne.add(x, w, g);
                    }
                }

                float wallErr = wallError(l, r);
                if (STEER_WALLS && gyroReady()) {  // the walls only nudge the heading target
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
                else if (STEER_WALLS)
                    steeringAdjustment = constrain(WALL_STEER_GAIN * wallErr, -5.0f, 5.0f);

                if (LOG_MOVE == 1 && sensorTurn == 2) {          // text, for the log file
                    long lp, rp;
                    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
                        lp = leftEncoderCount;
                        rp = rightEncoderCount;
                    }
                    Serial.print("mv cm="); Serial.print((lp + rp) / 2.0f / TICKS_PER_CM, 1);
                    Serial.print(" LR=");   Serial.print(lp - rp);
                    Serial.print(" st=");   Serial.print(steeringAdjustment, 1);
                    Serial.print(" L=");    Serial.print(l, 1);
                    Serial.print(" R=");   Serial.print(r, 1);
                    Serial.print(" werr=");   Serial.print(wallErr, 1);
                    Serial.print(" desYaw="); Serial.print(desiredYaw - headingRef, 1);
                    Serial.print(" yaw=");    Serial.println(gyroYaw() - headingRef, 1);
                }
                if (LOG_MOVE == 2 && sensorTurn == 2) {          // Teleplot graph lines
                    Serial.print(">L:");      Serial.println(l, 1);
                    Serial.print(">R:");      Serial.println(r, 1);
                    Serial.print(">werr:");   Serial.println(wallErr, 1);
                    Serial.print(">desYaw:"); Serial.println(desiredYaw - headingRef, 1);
                    Serial.print(">yaw:");    Serial.println(gyroYaw() - headingRef, 1);
                }
            }
        }

        if (gyroReady()) {   // the gyro holds that heading on every loop
            gyroUpdate();    // always, so the heading stays right for the next turn and the log
            if (STEER_GYRO)
                steeringAdjustment = constrain(headingKp * (gyroYaw() - desiredYaw) + HEADING_KD * gyroRate(),
                                               -5.0f, 5.0f);
        }
        /// Teleplot graph lines for the gyro tuning stages (3 = gyro only, 4 = gyro + walls)
        static unsigned long lastHeadingPlotMs = 0;
        const unsigned long nowMs = millis();

        if (TUNE_STAGE == 3 && gyroReady() && nowMs - lastHeadingPlotMs >= 25) {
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

        if (LINE_MODE && micros() - lastIrCheck >= 3000) {   // marker check every 3 ms
            lastIrCheck = micros();
            if (markerUpdate(mazeOdoCm + (leftPos + rightPos) / 2.0f / TICKS_PER_CM) == MARKER_FOUND) {
                Serial.println("Special cell found - stopping the move");
                lineModePending = true;
                reached = true;
                stopMotors();
                break;
            }
        }

#if STEER_ENC
        // Left wheel ahead = robot turning right -> positive = steer left
        steeringAdjustment = constrain(ENC_SYNC_KP * (float)(leftPos - rightPos), -5.0f, 5.0f);
#endif

        // Distance uses the AVERAGE of both wheels. With a separate target per wheel, the wheel
        // that got ahead (because of steering) stopped first and the other one caught up,
        // spinning the robot at the end of every move and undoing the steering.
        float eAvg  = ((float)(targetL + targetR) - (float)(leftPos + rightPos)) / 2.0f;
        float eL    = eAvg;
        float dedtL = (eL - eprevL) / deltaT;
        eintegralL += eL * deltaT;
        float uL = kpL * eL + kdL * dedtL + kiL * eintegralL;

        float eR    = eAvg;
        float dedtR = (eR - eprevR) / deltaT;
        eintegralR += eR * deltaT;
        float uR = kpR * eR + kdR * dedtR + kiR * eintegralR;

        float pwrL = fabs(uL);
        float pwrR = fabs(uR);

        if (pwrL > MAX_DUTY)
            pwrL = MAX_DUTY;
        if (pwrR > MAX_DUTY)
            pwrR = MAX_DUTY;

        float steer = steeringAdjustment;
#if MOVE_PROFILE
        // Speed profile. Without it the duty jumped 0 -> MAX_DUTY in one loop (kick at the start)
        // and stayed at MAX_DUTY until ~0.2 cm from the target (kp saturates), then the robot
        // slammed to a stop while the +-5 steering pivoted it on one wheel (kick at the end).
        float rampCap  = MOVE_START_DUTY + (MAX_DUTY - MOVE_START_DUTY) *
                         (float)(millis() - startTime) / MOVE_RAMP_MS;
        float remCm    = fabs(eAvg) / TICKS_PER_CM;
        float decelCap = MOVE_END_DUTY + (MAX_DUTY - MOVE_END_DUTY) * remCm / MOVE_DECEL_CM;
        float cap      = min(rampCap, decelCap);
        if (pwrL > cap) pwrL = cap;
        if (pwrR > cap) pwrR = cap;
        // Feedforward for the left/right motor mismatch, which changes with duty: at MAX_DUTY
        // the robot drifts right (needs + steering), near MOVE_END_DUTY it swings left
        // (left deadband 16 vs right 13). Teleplot 2026-11-30: steering +1 cruising, -2..-3 at the stop.
        float base = min(pwrL, pwrR);
        float k    = constrain((base - MOVE_END_DUTY) / (MAX_DUTY - MOVE_END_DUTY), 0.0f, 1.0f);
        steer += MOVE_FF_LOW + (MOVE_FF_HIGH - MOVE_FF_LOW) * k;
        // Steering in proportion to the duty: a fixed +-5 on a near-zero duty is a pivot turn
        float steerMax = MOVE_STEER_FRAC * base;
        steer = constrain(steer, -steerMax, steerMax);
#endif

        // When a wheel runs backwards (overshoot), the steering has to be flipped for it,
        // otherwise it turns the robot the wrong way
        pwrL -= (uL > 0) ? steer : -steer;
        pwrR += (uR > 0) ? steer : -steer;

        if (pwrL > MAX_DUTY + 5)
            pwrL = MAX_DUTY + 5;
        if (pwrL < 0)
            pwrL = 0;
        if (pwrR > MAX_DUTY + 5)
            pwrR = MAX_DUTY + 5;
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
    if (LOG_MOVE) {
        Serial.print("move done: L=");  Serial.print(lastMoveL);
        Serial.print(" R=");            Serial.print(lastMoveR);
        Serial.print(" LR=");           Serial.print(lastMoveL - lastMoveR);
        Serial.print(" gyro=");         Serial.print(gyroYaw() - headingRef, 1);
        Serial.print(" ms=");           Serial.print(millis() - startTime);
        Serial.println(reached ? "" : " (TIMEOUT)");
    }
    lastMoveOk = reached && (!gyroReady() || fabs(gyroYaw() - headingRef) < MOVE_MAX_YAW_DEV);
    if (gyroReady() && lastMoveOk && !applyHoldFix() && HEADING_FROM_WALLS) applyWallHeadingFix();
}

// Stages 1-4: one test run per hand signal, then a summary line.
void stageRun() {
    static int run = 0;
    waitForHandSignal();
    if (gyroReady()) gyroCalibrate();   // robot is still: fresh bias
    gyroResetYaw();
    headingRef = 0.0f;                  // straight ahead = the way you placed it
    statSumErr2 = statSumYaw2 = 0.0f;
    statN = statClose = 0;
    headingFixTotal = 0.0f;

    readAllSensors();
    Serial.print("start L="); Serial.print(leftDist, 1);
    Serial.print(" F=");      Serial.print(frontDist, 1);
    Serial.print(" R=");      Serial.println(rightDist, 1);

    long sumL = 0, sumR = 0;
    int  cells = 0;
    float maxYaw = 0.0f;
    for (int c = 0; c < TUNE_CELLS; c++) {
        if (c > 0) readAllSensors();
        if (frontDist > 0.1f && frontDist <= FRONT_TARGET_CM + FRONT_SLOW_CM) {
            Serial.println("End wall reached.");
            break;
        }
        moveForwardPID();
        sumL += lastMoveL;
        sumR += lastMoveR;
        cells++;
        if (fabs(gyroYaw()) > maxYaw) maxYaw = fabs(gyroYaw());
    }

    run++;
    Serial.print("RESULT run=");  Serial.print(run);
    Serial.print(" stage=");      Serial.print(TUNE_STAGE);
    Serial.print(" cells=");      Serial.print(cells);
    Serial.print(" L=");          Serial.print(sumL);
    Serial.print(" R=");          Serial.print(sumR);
    Serial.print(" LR=");         Serial.print(sumL - sumR);
    Serial.print(" encCm=");      Serial.print((sumL + sumR) / 2.0f / TICKS_PER_CM, 1);
    Serial.print(" gyroEnd=");    Serial.print(gyroYaw(), 1);
    Serial.print(" gyroMaxEnd="); Serial.print(maxYaw, 1);
    if (statN > 0) {
        Serial.print(" rmsWallErr="); Serial.print(sqrt(statSumErr2 / statN), 2);
        Serial.print(" closeFrac=");  Serial.print((float)statClose / statN, 2);
    }
    Serial.println();
    Serial.println("Now measure: distance driven (cm) and sideways drift from the start line (cm).");
}

// Wall-centring autotune, one set at a time. Needs a straight corridor with walls on
// both sides and at both ends; robot axle on the centre of cell 1, facing down it.
// Each set: wait for the hand signal, drive TUNE_MOVES cells, turn 180, drive back,
// turn 180 (ends at the start facing forward), print the result, then wait again.
// Cost (lower is better) = RMS wall error (cm) + 0.1 x RMS heading deviation (deg)
//                          + 5 x fraction of samples with a wall closer than 1 cm.
const float TUNE_GAINS[]  = {2.0f, 3.0f, 4.0f};
const float TUNE_LIMITS[] = {6.0f, 10.0f};
const float TUNE_KPS[]    = {1.0f, 1.5f};
const int   TUNE_SETS     = 12;

void tuneParams(int i, float &g, float &lim, float &kp) {
    g   = TUNE_GAINS[i / 4];
    lim = TUNE_LIMITS[(i / 2) % 2];
    kp  = TUNE_KPS[i % 2];
}

// Waits for a hand over the front sensor (3 readings under 5 cm), then for it to go away.
void waitForHandSignal() {
    Serial.println("Centre the robot in cell 1, then cover the front sensor with your hand and take it away.");
    int seen = 0;
    while (seen < 3) {
        seen = (readUltrasonic(PIN_ULTRA_FRONT_TRIG, PIN_ULTRA_FRONT_ECHO) < 5.0f) ? seen + 1 : 0;
        delay(60);
    }
    Serial.println("Hand seen - take it away.");
    while (readUltrasonic(PIN_ULTRA_FRONT_TRIG, PIN_ULTRA_FRONT_ECHO) < 10.0f) delay(60);
    Serial.println("Starting in 3 s. Keep clear and do not touch the robot.");
    delay(3000);
}

void runWallAutotune() {
    float costs[TUNE_SETS];
    bool  ran[TUNE_SETS] = {false};

    for (int i = TUNE_START_SET; i < TUNE_SETS; i++) {
        float g, lim, kp;
        tuneParams(i, g, lim, kp);
        Serial.print("Next: set ");   Serial.print(i);
        Serial.print("  wallGain=");  Serial.print(g, 1);
        Serial.print("  maxYaw=");    Serial.print(lim, 1);
        Serial.print("  headKp=");    Serial.println(kp, 1);

        waitForHandSignal();
        if (gyroReady()) gyroCalibrate();   // robot is still: fresh bias
        gyroResetYaw();
        headingRef = 0.0f;                  // straight ahead = the way you placed it

        wallYawGain = g;
        maxWallYaw  = lim;
        headingKp   = kp;
        statSumErr2 = statSumYaw2 = 0.0f;
        statN = statClose = 0;

        for (int leg = 0; leg < 2; leg++) {
            for (int c = 0; c < TUNE_MOVES; c++) {
                if (gyroReady()) gyroCalibrate(100);
                readAllSensors();
                moveForwardPID();
            }
            readAllSensors();
            if (frontDist < FRONT_WALL_CM) alignToFrontWall();
            turnBy(180.0f);
        }

        if (statN == 0) {
            Serial.println("No walls seen: check the corridor. Set skipped.");
            continue;
        }

        float rmsErr    = sqrt(statSumErr2 / statN);
        float rmsYaw    = sqrt(statSumYaw2 / statN);
        float closeFrac = (float)statClose / statN;
        costs[i] = rmsErr + 0.1f * rmsYaw + 5.0f * closeFrac;
        ran[i]   = true;

        Serial.println("tune,set,wallGain,maxYaw,headKp,rmsErr,rmsYaw,closeFrac,cost");
        Serial.print("tune,");        Serial.print(i);         Serial.print(',');
        Serial.print(g, 1);           Serial.print(',');
        Serial.print(lim, 1);         Serial.print(',');
        Serial.print(kp, 1);          Serial.print(',');
        Serial.print(rmsErr, 2);      Serial.print(',');
        Serial.print(rmsYaw, 2);      Serial.print(',');
        Serial.print(closeFrac, 2);   Serial.print(',');
        Serial.println(costs[i], 2);
    }

    int best = -1;
    for (int i = TUNE_START_SET; i < TUNE_SETS; i++)
        if (ran[i] && (best < 0 || costs[i] < costs[best])) best = i;

    if (best >= 0) {
        float g, lim, kp;
        tuneParams(best, g, lim, kp);
        Serial.println("===== BEST =====");
        Serial.print("#define WALL_YAW_GAIN "); Serial.print(g, 1);   Serial.println("f");
        Serial.print("#define MAX_WALL_YAW ");  Serial.print(lim, 1); Serial.println("f");
        Serial.print("#define HEADING_KP ");    Serial.print(kp, 1);  Serial.println("f");
        Serial.print("// cost = ");             Serial.println(costs[best], 2);
    }
}

// ================================================================
// MAZE MAPPING RUN (MAZE_EXPLORE = 1)
// ================================================================
Maze    mazeMap;
uint8_t mazeCell    = 0;           // where the robot is
uint8_t mazeHeading = DIR_NORTH;   // where it faces (North = the way it was placed)
Move    mazeRoute[MAZE_MAX_CELLS];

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

// A side reading from WALL_THRESHOLD up to this is unsure (robot off centre, wall seen at an
// angle, a post). Seen: walls 0-8.5, open sides 22+, one wrong "open" at 11.7.
#define SIDE_UNSURE_CM 18.0f

// Records one side reading. An unsure side reading does not overwrite a side that is
// already known (e.g. a clear front reading taken in the neighbouring cell).
void recordSide(uint8_t dir, float d, bool isSide) {
    bool wall   = d < (isSide ? WALL_THRESHOLD : FRONT_WALL_CM);
    bool unsure = isSide && !wall && d < SIDE_UNSURE_CM;
    if (unsure && mazeMap.isKnown(mazeCell, dir)) {
        Serial.print(mazeMap.hasWall(mazeCell, dir) ? F(" wall(kept)") : F(" open(kept)"));
        return;
    }
    mazeMap.setWall(mazeCell, dir, wall);
    Serial.print(wall ? F(" wall") : (unsure ? F(" open?") : F(" open")));
}

// Robot is stopped on a cell centre: record front, left and right, mark the cell visited.
void senseCell() {
    if (gyroReady()) gyroCalibrate(100);   // robot is still: refresh the gyro bias
    float f, l, r;
    senseMedian(f, l, r);
    if (f < FRONT_WALL_CM) {               // wall ahead: square up on it, then read again
        alignToFrontWall();
        senseMedian(f, l, r);
    }
    Serial.print(F("cell (")); Serial.print(mazeMap.xOf(mazeCell));
    Serial.print(',');        Serial.print(mazeMap.yOf(mazeCell));
    Serial.print(F(") facing ")); Serial.print("NESW"[mazeHeading]);
    Serial.print(F("  F="));   Serial.print(f, 1); recordSide(mazeHeading, f, false);
    Serial.print(F("  L="));   Serial.print(l, 1); recordSide(dirLeft(mazeHeading), l, true);
    Serial.print(F("  R="));   Serial.print(r, 1); recordSide(dirRight(mazeHeading), r, true);
    Serial.println();
    mazeMap.setVisited(mazeCell);
}

void faceDir(uint8_t dir) {
    uint8_t diff = (dir - mazeHeading) & 3;
    if (diff == 1)      turnBy(90.0f);
    else if (diff == 2) turnBy(180.0f);
    else if (diff == 3) turnBy(-90.0f);
    mazeHeading = dir;
}

// ---- Dead-end squaring ----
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

// Robot faces away from a wall: back into it, reset the gyro, drive to the cell centre.
// The gyro is reset only if the robot really squared up on a wall.
bool squareOnBackWall() {
    float cm = 0.0f;
    if (!backIntoWall(cm)) {
        Serial.print(F("  no wall behind (backed ")); Serial.print(cm, 1);
        Serial.println(F(" cm) - gyro not reset"));
        driveStraightCm(cm);   // undo the reverse
        return false;
    }
    float drift = gyroYaw() - headingRef;   // how far off the gyro's "straight" was
    if (gyroReady()) gyroCalibrate();       // robot is still against the wall: fresh bias
    gyroResetYaw();
    headingRef = 0.0f;
    Serial.print(F("  squared on the wall: backed "));  Serial.print(cm, 1);
    Serial.print(F(" cm, gyro was off by "));         Serial.print(drift, 1);
    Serial.println(F(" deg -> reset"));
    driveStraightCm(BUMP_TO_CENTER_CM);
    return true;
}

// Map says: walls in front, left and right of the robot.
bool atDeadEnd() {
    return mazeMap.hasWall(mazeCell, mazeHeading) &&
           mazeMap.hasWall(mazeCell, dirLeft(mazeHeading)) &&
           mazeMap.hasWall(mazeCell, dirRight(mazeHeading));
}

// Squares on the wall ahead at the exact centre distance, if there is one. Prints the result.
void centreOnFrontWall(const __FlashStringHelper *name) {
    if (gyroReady()) gyroCalibrate(100);   // robot is still: refresh the gyro bias
    float f, l, r;
    senseMedian(f, l, r);
    if (f >= FRONT_WALL_CM) {
        Serial.print(F("  no ")); Serial.print(name); Serial.println(F(" wall to centre on - skipped"));
        return;
    }
    alignToFrontWall(FRONT_CENTER_CM);
    senseMedian(f, l, r);
    Serial.print(F("  centred on ")); Serial.print(name);
    Serial.print(F(" wall: F="));     Serial.println(f, 1);
}

// No-touch dead-end centring. The robot faces the dead-end wall and must end facing exitDir
// (the way back). Wall ahead -> forward position; turn right, side wall -> sideways position;
// turn right again -> facing the exit. Same 180 degrees in total as a plain U-turn.
void deadEndCentre(uint8_t exitDir) {
    Serial.println(F("  dead end: centring on the end wall and a side wall (no touch)"));
    centreOnFrontWall(F("end"));
    faceDir(dirRight(mazeHeading));
    centreOnFrontWall(F("side"));
    faceDir(exitDir);
}

// Start cell: outer walls behind and to the left. Turn to the back wall (forward position),
// then to the left wall (sideways position), then back to North.
void startCentre() {
    Serial.println(F("Start: centring on the back and left walls (no touch)"));
    faceDir(DIR_SOUTH);
    centreOnFrontWall(F("back"));
    faceDir(DIR_WEST);
    centreOnFrontWall(F("left"));
    faceDir(DIR_NORTH);
}

// Turns to dir. A U-turn in a dead end also centres the robot first (DEADEND_CENTER, no touch)
// or squares up on the wall and resets the gyro (DEADEND_SQUARE, touches).
void faceDirSquaring(uint8_t dir) {
    bool uTurn = dir == dirBack(mazeHeading);
    bool dead  = uTurn && atDeadEnd();
    if (dead && DEADEND_CENTER) {
        deadEndCentre(dir);
        return;
    }
    if (dead && DEADEND_SQUARE) Serial.println(F("  dead end: turn around and square up on the wall"));
    faceDir(dir);
    if (dead && DEADEND_SQUARE) squareOnBackWall();
}

bool mazeAbort = false;   // set by driveOneCell when a move went wrong: the run stops

// Drives one cell ahead. Checks the front first: false = a wall is there after all and the
// robot does not move (or mazeAbort: the move went wrong). The map is corrected only while
// exploring (updateMap = true).
bool driveOneCell(bool updateMap) {
    float f, l, r;
    senseMedian(f, l, r);
    if (f < FRONT_WALL_CM) {
        if (updateMap) {
            Serial.println(F("  wall ahead after all - map corrected, not moving"));
            mazeMap.setWall(mazeCell, mazeHeading, true);
        } else {
            Serial.println(F("  wall ahead that is not in the map - stopping (map unchanged)"));
        }
        return false;
    }
    moveForwardPID();
    mazeCell = mazeMap.neighbour(mazeCell, mazeHeading);
    if (!lastMoveOk) {
        Serial.println(F("STOP: move timed out or ended far off course (stuck or hit a wall?)"));
        mazeAbort = true;
        return false;
    }
    return true;
}

// Drives a planned route on the finished map. The map is not changed.
// Before every turn it squares up on a front wall and refreshes the gyro bias, as exploring does.
bool driveRoute(const Move moves[], int count) {
    for (int i = 0; i < count; i++) {
        if (gyroReady()) gyroCalibrate(100);
        float f, l, r;
        senseMedian(f, l, r);
        if (f < FRONT_WALL_CM) alignToFrontWall();
        faceDirSquaring((mazeHeading + moves[i].turn + 4) & 3);
        for (uint8_t c = 0; c < moves[i].cells; c++)
            if (!driveOneCell(false)) return false;
    }
    float f, l, r;
    senseMedian(f, l, r);
    if (f < FRONT_WALL_CM) alignToFrontWall();
    return true;
}

void exploreMaze() {
    mazeMap.reset(MAZE_SIZE);
    mazeMap.setGoal(MAZE_GOAL);
    mazeCell    = 0;
    mazeHeading = DIR_NORTH;

    Serial.print(F("MAZE MAPPING ")); Serial.print(MAZE_SIZE); Serial.print('x'); Serial.println(MAZE_SIZE);
    Serial.println(F("Place the robot in the bottom-left cell, maze ahead and to the right."));
    waitForHandSignal();
    if (gyroReady()) gyroCalibrate();
    gyroResetYaw();
    headingRef = 0.0f;
    if (DEADEND_CENTER) {          // no touch: centre on the outer walls behind and to the left
        startCentre();
    } else if (DEADEND_SQUARE) {   // the start cell always has the outer wall behind the robot
        Serial.println(F("Start: square up on the wall behind"));
        squareOnBackWall();
    }

    unsigned long start = millis();
    uint16_t      moves = 0;
    bool          ok    = true;
    while (true) {
        senseCell();
        uint8_t dir;
        if (!nextExploreDir(mazeMap, mazeCell, mazeHeading, dir)) break;   // nothing left to visit
        faceDirSquaring(dir);
        if (!driveOneCell(true)) {
            if (mazeAbort) { ok = false; break; }
            continue;                        // wall found after the turn: sense again and re-plan
        }
        if (++moves >= 400) {
            Serial.println(F("STOP: too many moves (sensor or drive problem?)"));
            ok = false;
            break;
        }
    }
    stopMotors();

    Serial.println();
    Serial.println(ok ? F("=== MAPPING DONE ===") : F("=== MAPPING STOPPED ==="));
    Serial.print(F("moves="));    Serial.print(moves);
    Serial.print(F(" visited=")); Serial.print(mazeMap.visitedCount());
    Serial.print('/');            Serial.print(mazeMap.cellCount());
    Serial.print(F(" time="));    Serial.print((millis() - start) / 1000); Serial.print(F(" s"));
    Serial.print(F(" heading fix total=")); Serial.print(headingFixTotal, 1); Serial.println(F(" deg"));
    printMaze(mazeMap, Serial);

    int n = planRoute(mazeMap, 0, DIR_NORTH, mazeMap.goal(), mazeRoute, MAZE_MAX_CELLS);
    Serial.print(F("Route start -> G: ")); printRoute(mazeRoute, n, Serial);
    Serial.println(shortestRouteProven(mazeMap, 0) ? F("Shortest route proven") : F("Shortest route NOT proven"));

    if (!ok) return;
    n = planRoute(mazeMap, mazeCell, mazeHeading, 0, mazeRoute, MAZE_MAX_CELLS);
    Serial.print(F("Driving back to start: ")); printRoute(mazeRoute, n, Serial);
    if (n > 0 && driveRoute(mazeRoute, n)) {
        faceDir(DIR_NORTH);
        Serial.println(F("Back at start, facing North. Check it is in the start cell."));
    } else if (n > 0) {
        Serial.println(mazeAbort ? F("Return stopped: move went wrong") : F("Return stopped: unexpected wall"));
        printMaze(mazeMap, Serial);
    }
    stopMotors();
}

// Dead-end test (env:deadend_test). Place the robot in a dead-end cell FACING OUT (open side
// ahead, so the hand signal works). It turns to the dead-end wall, squares on it by distance,
// turns back, backs into the wall, prints the measured BUMP_TO_CENTER_CM, resets the gyro and
// drives to the centre. Repeat with a new hand signal.
void deadEndTest() {
    Serial.println(F("\nDEAD-END TEST: robot centred in a dead-end cell, facing OUT of it."));
    waitForHandSignal();
    if (gyroReady()) gyroCalibrate();
    gyroResetYaw();
    headingRef = 0.0f;

    turnBy(180.0f);                        // face the dead-end wall
    float f, l, r;
    senseMedian(f, l, r);
    if (f >= FRONT_WALL_CM) {
        Serial.println(F("No wall found after turning: place the robot in a dead end."));
        return;
    }
    alignToFrontWall();
    senseMedian(f, l, r);
    Serial.print(F("facing the dead end: F=")); Serial.print(f, 1);
    Serial.print(F(" L="));                     Serial.print(l, 1);
    Serial.print(F(" R="));                     Serial.println(r, 1);

    turnBy(180.0f);                        // back to the wall
    float cm = 0.0f;
    if (!backIntoWall(cm)) {
        Serial.print(F("No wall met within ")); Serial.print(BUMP_MAX_CM, 0);
        Serial.println(F(" cm: check BUMP_MAX_CM / BUMP_DUTY"));
        driveStraightCm(cm);
        return;
    }
    float drift = gyroYaw() - headingRef;
    Serial.print(F("backed "));                         Serial.print(cm, 1);
    Serial.print(F(" cm, heading error before reset ")); Serial.print(drift, 1);
    Serial.println(F(" deg (= error of the two 180 turns + how straight it was placed)"));
    Serial.print(F("Measured BUMP_TO_CENTER_CM = "));   Serial.print(cm - FRONT_MARGIN_CM, 1);
    Serial.print(F("   (config.h now: "));             Serial.print(BUMP_TO_CENTER_CM, 1);
    Serial.println(F(")"));

    if (gyroReady()) gyroCalibrate();
    gyroResetYaw();
    headingRef = 0.0f;
    driveStraightCm(BUMP_TO_CENTER_CM);
    senseMedian(f, l, r);
    Serial.print(F("after driving to the centre: L=")); Serial.print(l, 1);
    Serial.print(F(" R="));                             Serial.print(r, 1);
    Serial.println(F("   Now check by eye: wheel axle on the cell centre, robot straight."));
}

// No-touch centring test (DEADEND_TEST = 2). Place the robot in a dead-end cell FACING OUT,
// a little off centre on purpose. It turns to the end wall, centres on it and on a side wall,
// ends facing out again and prints the side readings before and after.
void centreTest() {
    Serial.println(F("\nNO-TOUCH CENTRING TEST: robot in a dead-end cell, facing OUT of it."));
    waitForHandSignal();
    if (gyroReady()) gyroCalibrate();
    gyroResetYaw();
    headingRef  = 0.0f;
    mazeHeading = DIR_NORTH;               // test frame: "North" = the way out

    float f, l, r;
    senseMedian(f, l, r);
    Serial.print(F("before: L=")); Serial.print(l, 1);
    Serial.print(F(" R="));        Serial.print(r, 1);
    Serial.print(F("  (offset from centre ")); Serial.print((l - r) / 2.0f, 1);
    Serial.println(F(" cm, + = right of centre)"));

    faceDir(DIR_SOUTH);                    // face the dead-end wall
    deadEndCentre(DIR_NORTH);              // centre, end facing out again

    senseMedian(f, l, r);
    Serial.print(F("after:  L=")); Serial.print(l, 1);
    Serial.print(F(" R="));        Serial.print(r, 1);
    Serial.print(F("  (offset from centre ")); Serial.print((l - r) / 2.0f, 1);
    Serial.print(F(" cm)  heading vs start ")); Serial.print(gyroYaw() - headingRef, 1);
    Serial.println(F(" deg"));
    Serial.println(F("Check by eye: axle on the cell centre, equal gaps left and right."));
}

void setup() {
    Serial.begin(115200);
    delay(1000);

    initEncoders();
    if (LINE_MODE) lineBegin();

    if (!gyroBegin()) {
        Serial.println("MPU-6050 NOT FOUND: no heading hold, encoder turns");
    } else {
        Serial.println("Calibrating gyro, keep the robot still...");
        if (!gyroCalibrate()) Serial.println("Warning: robot moved during gyro calibration");
    }

    pinMode(PIN_LEFT_RPWM, OUTPUT);
    pinMode(PIN_LEFT_LPWM, OUTPUT);
    pinMode(PIN_RIGHT_RPWM, OUTPUT);
    pinMode(PIN_RIGHT_LPWM, OUTPUT);

    pinMode(PIN_ULTRA_FRONT_TRIG, OUTPUT);
    pinMode(PIN_ULTRA_FRONT_ECHO, INPUT);
    pinMode(PIN_ULTRA_LEFT_TRIG, OUTPUT);
    pinMode(PIN_ULTRA_LEFT_ECHO, INPUT);
    pinMode(PIN_ULTRA_RIGHT_TRIG, OUTPUT);
    pinMode(PIN_ULTRA_RIGHT_ECHO, INPUT);

    prevT = micros();
    t0    = millis();

    Serial.println("========================================");
    Serial.println("WALL FOLLOWER - READY");
    Serial.println("Auto start in 3 seconds...");
    Serial.println("Priority: Left -> Right -> Front");
    Serial.println("========================================");

    if (TUNE_STAGE != 0) {
        Serial.print("TUNE STAGE ");     Serial.print(TUNE_STAGE);
        Serial.print("  cells=");        Serial.print(TUNE_CELLS);
        Serial.print("  ticks/cell=");   Serial.print(TICKS_PER_CELL_25CM, 0);
        Serial.print("  kpL=");          Serial.print(kpL, 2);
        Serial.print("  kpR=");          Serial.print(kpR, 2);
        Serial.print("  encSyncKp=");    Serial.print(ENC_SYNC_KP, 3);
        Serial.print("  headKp=");       Serial.print(headingKp, 2);
        Serial.print("  headKd=");       Serial.print(HEADING_KD, 3);
        Serial.print("  wallYawGain=");  Serial.print(wallYawGain, 1);
        Serial.print("  maxWallYaw=");   Serial.println(maxWallYaw, 1);
        if (TUNE_STAGE >= 3 && !gyroReady()) Serial.println("WARNING: no gyro - stage 3/4 will not steer");
        return;
    }

    if (AUTOTUNE_WALLS) runWallAutotune();
}

void loop() {
    if (DEADEND_TEST == 1) { deadEndTest(); return; }   // bump test, one per hand signal
    if (DEADEND_TEST == 2) { centreTest();  return; }   // no-touch test, one per hand signal
    if (TUNE_STAGE != 0) { stageRun(); return; }
    if (MAZE_EXPLORE) {   // one mapping run; press reset for another
        static bool done = false;
        if (!done) { done = true; exploreMaze(); }
        return;
    }
    if (AUTOTUNE_WALLS) return;   // autotune runs once in setup()

    if (!started && millis() - t0 >= 3000) {
        started = true;
        Serial.println("\n=== STARTING AUTO DRIVE ===");
    }

    if (started) {
        navigateStep();
    }

    delay(50);
}
