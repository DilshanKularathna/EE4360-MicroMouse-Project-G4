#ifndef STRAIGHT_MOVE_H
#define STRAIGHT_MOVE_H

#include <Arduino.h>
#include "config.h"

// Straight moves: distance PID on the encoders, gyro heading hold, wall centring,
// speed ramp / slow-down and motor-mismatch feedforward. Tuning values are in config.h
// (SpeedProfile rows, MOVE_*, HOLD_*, WALL_FIT_*, CLOSE_WALL_*).

// What a move does. Set by the sketch (tuning stages switch parts off).
// The defaults are the normal maze run.
struct DriveOptions {
    bool    steerWalls       = true;    // side walls shift the heading target (stage 4, maze)
    bool    steerGyro        = true;    // gyro holds the heading (stages 3-4, maze)
    bool    steerEnc         = false;   // keep left/right ticks equal instead (stage 2)
    bool    headingFromWalls = true;    // after a move: correct headingRef from the wall angle
    bool    holdFix          = true;    // after a move: correct headingRef from the held centring angle
    bool    whiteCheck       = false;   // sample the IR array for the white cell (needs lineBegin())
    bool    lineMarker       = false;   // watch for the special-cell pattern (needs lineBegin())
    bool    markerStop       = true;    // ...and stop the move on it (false: only count white floor)
    bool    plotHeading      = false;   // Teleplot target_deg / yaw_deg / steering_pct (stage 3)
    uint8_t logMove          = 0;       // 0 = off, 1 = text lines, 2 = Teleplot lines
};
extern DriveOptions driveOpt;

// ---- Speed row in use (config.h SpeedProfile) ----
extern const SpeedProfile *activeSpeed;
extern float wallYawGain;   // copied from the row by useSpeed(); the autotune changes them
extern float maxWallYaw;
extern float headingKp;
void useSpeed(const SpeedProfile &p);

// ---- Moves ----
void moveForwardPID();                  // one cell
void moveForwardCells(uint8_t cells);   // several cells in one continuous move

// ---- Results of the last move ----
extern long  lastMoveL, lastMoveR;      // encoder counts at the end of the last move
extern bool  lastMoveOk;                // false = timed out or ended far off its heading
extern bool  lastMoveTimedOut;          // why: the move timed out...
extern float lastMoveYawDev;            // ...and/or ended this far off its heading (deg)
extern float mazeOdoCm;                 // distance driven in straight moves, kept across moves
extern bool  lineModePending;           // the special-cell pattern was found during a move

// ---- Centring statistics, summed over moves (tuning runs / autotune) ----
extern float statSumErr2;               // sum of wall error^2 (cm^2)
extern float statSumYaw2;               // sum of heading deviation^2 (deg^2)
extern int   statN;
extern int   statClose;                 // samples with a wall closer than 1 cm

#endif // STRAIGHT_MOVE_H
