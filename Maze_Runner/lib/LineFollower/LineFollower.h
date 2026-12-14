#ifndef LINE_FOLLOWER_H
#define LINE_FOLLOWER_H

#include <Arduino.h>

// IR line follower (algorithm and tuning from Arduino_Test/irarray_test/ir_02.cpp),
// plus marker-cell detection and a full "line mode" for the maze.
// Pins, calibration and gains are in include/config.h (IR_PINS, LINE_*, MARKER_*).
// Sensor 0 = robot's right most, 7 = left most. Position 0..7000, 3500 = centred.
// Motors go through setMotors() (duty %, bare-metal 20 kHz PWM), like the rest of the robot.

struct LineStep {
    int  position;   // 0..7000 (0 or 7000 when the line is lost)
    int  error;      // position - 3500
    float leftDuty;  // duty % sent to setMotors() (bare-metal 20 kHz PWM)
    float rightDuty;
    bool lost;       // total normalised value below LINE_LOST_SUM
    bool pivot;      // corner pivot running (line lost, turning towards its last side)
    bool brake;      // short counter-rotation right after a pivot (LINE_PIVOT_BRAKE_MS)
};

enum LineModeResult {
    LINE_DONE_END,     // line section finished: stopped on the 2nd white strip of the end special cell
    LINE_END_NO_MARKER,// black floor at the end of the line, but no end special cell within LINE_END_MARKER_MAX_CM
    LINE_DONE_LOST,    // line lost for LINE_LOST_MS
    LINE_NOT_FOUND,    // no line within LINE_SEARCH_MAX_CM
    LINE_NO_MARKER,    // the marker pattern did not complete (it was not the special cell)
    LINE_ABORTED       // abort callback returned true
};

enum MarkerState {
    MARKER_NONE,       // nothing yet
    MARKER_STARTED,    // white strip + start of the black square seen: may be the special cell
    MARKER_FOUND       // white - black - white pattern complete
};

// ---- Sensors ----
void    lineBegin();                                   // IR enable pin on; calibration from EEPROM
                                                       // (lineCalibrateByHand) or else config.h
void    lineSetCalibration(const int *white, const int *black);
bool    lineCalibrationSaved();                        // true = lineBegin() used the EEPROM calibration
bool    lineCalibrateByHand();                         // IR_CAL_MS of sampling while the robot is slid by
                                                       // hand; saves to EEPROM if every sensor saw both
                                                       // black and white (IR_CAL_MIN_RANGE). true = saved
void    lineEraseCalibration();                        // back to the config.h values at the next reset
void    linePrintCalibration(Print &out);              // the values in use, one line
void    lineReadSensors();                             // read all 8 (raw, normalised, black/white)
int     lineRaw(uint8_t i);
int     lineNorm(uint8_t i);                           // 0 = background, 1000 = line (curved)
bool    lineIsBlack(uint8_t i);                        // raw above the white/black midpoint
uint8_t lineBlackCount();
uint8_t lineWhiteCount();
int     lineContrast();                                // max - min raw of the 8 sensors

// ---- PID follower (same maths as ir_02 followLinePID) ----
void     lineReset();                                  // clear PID memory before following
int      linePosition();                               // reads the sensors
LineStep lineFollowStep(bool driveMotors = true);      // one PID step; call every ~5 ms
void     lineSetGains(float kp, float kd);             // PID gains for the runs after this (default LINE_KP / LINE_KD)

// ---- Odometry / straight drive helpers (encoders from MotorDriver) ----
void  lineOdoReset();                                  // remember the current encoder counts
float lineOdoCm();                                     // average distance since lineOdoReset()
void  lineDriveStraight(int duty);                     // one step at duty %, keeps L/R ticks equal

// ---- Marker cell: white strip / black square / white strip on the black maze floor ----
// travelledCm must keep increasing across moves (do not restart it at each cell).
void        markerReset();
MarkerState markerUpdate(float travelledCm);           // reads sensors, advances the pattern
MarkerState markerState();
const char *markerStepName();
float       markerWhiteCm();                           // cm of full-width white seen since the last call                          // current step: floor, white1, black, white2...
extern bool markerVerbose;                             // true = print each band with its length
// Where the black square and the second white strip started (travelledCm of markerUpdate, i.e.
// where the IR array was). false = the pattern has not got that far since markerReset().
bool        markerBands(float &blackStartCm, float &white2StartCm);

// ---- Skew over the marker: the angle between the robot and the band edges ----
// skewReset() before driving over the cell, skewUpdate(cm) after every sensor read (same cm as
// markerUpdate). skewMeasure: deg > 0 = the robot points to the right of the cell axis.
// A sensor that turns 'white' a little early also turns 'black' late, so edges to white and edges
// to black are averaged: the sensor bias cancels. Only the black square's entry (to black) and
// exit (to white) edges are used; the floor -> first white strip edge is unreliable. false =
// those two edges were not seen by both outer sensors.
void skewReset();
void skewUpdate(float travelledCm);
bool skewMeasure(float &deg, uint8_t &edges, bool print = true);   // print false: no Serial output
                                                                   // (robot still moving)

// ---- Full line mode ----
// finishMarker = true: if the marker is only STARTED, first drive straight until it is FOUND
// (gives up with LINE_NO_MARKER). Then drive straight to the line, follow it to its end, slow
// down and drive straight over the end special cell (white strip / black square / white strip),
// stop on its second white strip.
// abortCheck (optional) is polled every step; return true to stop (e.g. key press).
LineModeResult runLineMode(bool finishMarker, bool (*abortCheck)() = nullptr);
const char    *lineModeResultName(LineModeResult r);
// Line trace of the last runLineMode() (only when built with -DLINE_TRACE=1, env:mission_line):
// the settings, the stats (speed, loop time) and one sample every LINE_TRACE_MS.
// false = not built in, or no line followed yet. Into the run log it writes only what fits.
bool           lineTraceSave(Print &out);

// ---- QUICK line mode (mission_run DIP setting 9 only; runLineMode above is not affected) ----
// A separate copy of the line mode from the robot standing on the start special cell facing the line,
// with its own speeds and extras. Pass the QUICK_* values in a LineTuning (built in Mission.cpp).
struct LineTuning {
    int   searchDuty;     // slow search for the line
    float approachDuty;   // fast part of the search (fastCm)
    float endDuty;        // straight drive over the end special cell
    float endSlowCm;      // the last endSlowCm before the roll target at endSlowDuty (0 = off)
    float endSlowDuty;
    float baseDuty;       // line following: duty with the line centred
    float cornerDuty;     // ...and with |error| >= slowError (curves)
    int   slowError;
    float knownLenCm;     // > 0: the line is about this long (saved by an earlier run)...
    float brakeCm;        // ...so for the last brakeCm of it the base duty is at most brakeDuty,
    float brakeDuty;      //    and the end of the line is reached slowly
    void (*endStart)();   // called once when the end special cell drive starts (nullptr = none)
    void (*endTick)();    // called every step of the end special cell drive (nullptr = none)
    bool  handover;       // true: return LINE_DONE_END the moment the end special cell is FOUND, with
                          // the motors still running at endDuty (no roll to the centre, no stop, no
                          // print); the caller takes over at once (continuous fast run, MissionFlow)
};
// fastCm > 0: the first fastCm of the line search at tune.approachDuty (ramped), the rest at
// tune.searchDuty; the line check runs the whole time. The robot may already be moving when it is
// called (continuous fast run): the search simply carries on straight.
LineModeResult runLineModeQuick(float fastCm, const LineTuning &tune);
// Where the last quick line search first saw the line, in cm from where the search started
// (-1 = not found), and the distance followed on the line when its end was seen (-1 = no such run).
float lineSearchFoundCm();
float lineFollowedCm();
// The same speeds as lineFollowStep() but given by the caller (lineFollowStep uses the config.h values).
LineStep lineFollowStepAt(bool driveMotors, float baseDuty, float cornerDuty, int slowError);

// Phase timer of the quick line mode: phaseBegin() at its start; phaseMark(name) when a phase
// ends (prints "TIME name +dt ms (t ms)"); phasePrint() = every phase in one line.
void phaseBegin();
void phaseMark(const __FlashStringHelper *name);
void phasePrint(Print &out);

#endif // LINE_FOLLOWER_H