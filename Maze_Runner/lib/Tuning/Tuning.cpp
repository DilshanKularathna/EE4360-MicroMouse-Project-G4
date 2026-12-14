#include "Tuning.h"
#include "config.h"
#include "Gyro.h"
#include "Ultrasonic.h"
#include "Sensing.h"
#include "Turns.h"
#include "StraightMove.h"
#include "HeadingFix.h"
#include "MazeNav.h"

// Row used by the fast tuning stages (TUNE_SPEED=1): the stop-and-turn fast run row. Other: -DTUNE_FAST_ROW=...
#ifndef TUNE_FAST_ROW
#define TUNE_FAST_ROW SPEED_FAST3
#endif
#define TUNE_STR2(x) #x
#define TUNE_STR(x)  TUNE_STR2(x)

void printStageHeader(uint8_t stage, uint8_t cells, bool fast) {
    useSpeed(fast ? TUNE_FAST_ROW : SPEED_EXPLORE);
    Serial.print(F("TUNE STAGE "));     Serial.print(stage);
    Serial.print(fast ? F("  " TUNE_STR(TUNE_FAST_ROW)) : F("  SPEED_EXPLORE"));
    Serial.print(F("  duty="));         Serial.print(activeSpeed->topDuty, 0);
    Serial.print(F("  cells="));        Serial.print(cells);
    Serial.print(F("  ticks/cell="));   Serial.print(TICKS_PER_CELL_25CM, 0);
    Serial.print(F("  kpL="));          Serial.print(MOVE_KP_L, 2);
    Serial.print(F("  kpR="));          Serial.print(MOVE_KP_R, 2);
    Serial.print(F("  encSyncKp="));    Serial.print(ENC_SYNC_KP, 3);
    Serial.print(F("  headKp="));       Serial.print(headingKp, 2);
    Serial.print(F("  headKd="));       Serial.print(activeSpeed->headingKd, 3);
    Serial.print(F("  wallYawGain="));  Serial.print(wallYawGain, 1);
    Serial.print(F("  maxWallYaw="));   Serial.println(maxWallYaw, 1);
    if (stage >= 3 && !gyroReady()) Serial.println(F("WARNING: no gyro - stage 3/4 will not steer"));
}

// Stages 1-4: one test run per hand signal, then a summary line.
void stageRun(uint8_t stage, uint8_t cellsToDrive, bool fast) {
    static int run = 0;
    waitForHandSignal();
    if (gyroReady()) gyroCalibrate();   // robot is still: fresh bias
    gyroResetYaw();
    headingRef = 0.0f;                  // straight ahead = the way you placed it
    statSumErr2 = statSumYaw2 = 0.0f;
    statN = statClose = 0;
    headingFixTotal = 0.0f;

    readAllSensors();
    Serial.print(F("start L=")); Serial.print(leftDist, 1);
    Serial.print(F(" F="));      Serial.print(frontDist, 1);
    Serial.print(F(" R="));      Serial.println(rightDist, 1);

    long sumL = 0, sumR = 0;
    int  cells = 0;
    float maxYaw = 0.0f;
    if (fast) {   // fast row: one move over all cells, like a goal-run straight
        moveForwardCells(cellsToDrive);
        sumL   = lastMoveL;
        sumR   = lastMoveR;
        cells  = (int)((lastMoveL + lastMoveR) / 2.0f / TICKS_PER_CELL_25CM + 0.5f);
        maxYaw = fabs(gyroYaw());
    }
    for (int c = 0; c < (fast ? 0 : cellsToDrive); c++) {
        if (c > 0) readAllSensors();
        if (frontDist > 0.1f && frontDist <= FRONT_TARGET_CM + FRONT_SLOW_CM) {
            Serial.println(F("End wall reached."));
            break;
        }
        moveForwardPID();
        sumL += lastMoveL;
        sumR += lastMoveR;
        cells++;
        if (fabs(gyroYaw()) > maxYaw) maxYaw = fabs(gyroYaw());
    }

    run++;
    Serial.print(F("RESULT run="));  Serial.print(run);
    Serial.print(F(" stage="));      Serial.print(stage);
    Serial.print(F(" cells="));      Serial.print(cells);
    Serial.print(F(" L="));          Serial.print(sumL);
    Serial.print(F(" R="));          Serial.print(sumR);
    Serial.print(F(" LR="));         Serial.print(sumL - sumR);
    Serial.print(F(" encCm="));      Serial.print((sumL + sumR) / 2.0f / TICKS_PER_CM, 1);
    Serial.print(F(" gyroEnd="));    Serial.print(gyroYaw(), 1);
    Serial.print(F(" gyroMaxEnd=")); Serial.print(maxYaw, 1);
    if (statN > 0) {
        Serial.print(F(" rmsWallErr=")); Serial.print(sqrt(statSumErr2 / statN), 2);
        Serial.print(F(" closeFrac="));  Serial.print((float)statClose / statN, 2);
    }
    Serial.println();
    Serial.println(F("Now measure: distance driven (cm) and sideways drift from the start line (cm)."));
}

// Wall-centring autotune, one set at a time. Needs a straight corridor with walls on
// both sides and at both ends; robot axle on the centre of cell 1, facing down it.
// Each set: wait for the hand signal, drive movesEachWay cells, turn 180, drive back,
// turn 180 (ends at the start facing forward), print the result, then wait again.
// Cost (lower is better) = RMS wall error (cm) + 0.1 x RMS heading deviation (deg)
//                          + 5 x fraction of samples with a wall closer than 1 cm.
static const float TUNE_GAINS[]  = {2.0f, 3.0f, 4.0f};
static const float TUNE_LIMITS[] = {6.0f, 10.0f};
static const float TUNE_KPS[]    = {1.0f, 1.5f};
static const int   TUNE_SETS     = 12;

static void tuneParams(int i, float &g, float &lim, float &kp) {
    g   = TUNE_GAINS[i / 4];
    lim = TUNE_LIMITS[(i / 2) % 2];
    kp  = TUNE_KPS[i % 2];
}

void runWallAutotune(int startSet, int movesEachWay) {
    float costs[TUNE_SETS];
    bool  ran[TUNE_SETS] = {false};

    for (int i = startSet; i < TUNE_SETS; i++) {
        float g, lim, kp;
        tuneParams(i, g, lim, kp);
        Serial.print(F("Next: set "));   Serial.print(i);
        Serial.print(F("  wallGain="));  Serial.print(g, 1);
        Serial.print(F("  maxYaw="));    Serial.print(lim, 1);
        Serial.print(F("  headKp="));    Serial.println(kp, 1);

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
            for (int c = 0; c < movesEachWay; c++) {
                if (gyroReady()) gyroCalibrate(100);
                readAllSensors();
                moveForwardPID();
            }
            readAllSensors();
            if (frontDist < FRONT_WALL_CM) alignToFrontWall();
            turnBy(180.0f);
        }

        if (statN == 0) {
            Serial.println(F("No walls seen: check the corridor. Set skipped."));
            continue;
        }

        float rmsErr    = sqrt(statSumErr2 / statN);
        float rmsYaw    = sqrt(statSumYaw2 / statN);
        float closeFrac = (float)statClose / statN;
        costs[i] = rmsErr + 0.1f * rmsYaw + 5.0f * closeFrac;
        ran[i]   = true;

        Serial.println(F("tune,set,wallGain,maxYaw,headKp,rmsErr,rmsYaw,closeFrac,cost"));
        Serial.print(F("tune,"));        Serial.print(i);         Serial.print(',');
        Serial.print(g, 1);           Serial.print(',');
        Serial.print(lim, 1);         Serial.print(',');
        Serial.print(kp, 1);          Serial.print(',');
        Serial.print(rmsErr, 2);      Serial.print(',');
        Serial.print(rmsYaw, 2);      Serial.print(',');
        Serial.print(closeFrac, 2);   Serial.print(',');
        Serial.println(costs[i], 2);
    }

    int best = -1;
    for (int i = startSet; i < TUNE_SETS; i++)
        if (ran[i] && (best < 0 || costs[i] < costs[best])) best = i;

    if (best >= 0) {
        float g, lim, kp;
        tuneParams(best, g, lim, kp);
        Serial.println(F("===== BEST ====="));
        Serial.println(F("// copy into the SpeedProfile row in config.h:"));
        Serial.print(F("// hdgKp="));    Serial.print(kp, 1);
        Serial.print(F("  wallGain="));  Serial.print(g, 1);
        Serial.print(F("  wallMax="));   Serial.println(lim, 1);
        Serial.print(F("// cost = "));             Serial.println(costs[best], 2);
    }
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

// No-touch centring test (env:centre_test). Place the robot in a dead-end cell FACING OUT,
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
