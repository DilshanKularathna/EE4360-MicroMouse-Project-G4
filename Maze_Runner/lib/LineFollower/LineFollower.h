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
bool skewMeasure(float &deg, uint8_t &edges);

// ---- Full line mode ----
// finishMarker = true: if the marker is only STARTED, first drive straight until it is FOUND
// (gives up with LINE_NO_MARKER). Then drive straight to the line, follow it to its end, slow
// down and drive straight over the end special cell (white strip / black square / white strip),
// stop on its second white strip.
// abortCheck (optional) is polled every step; return true to stop (e.g. key press).
// fastCm > 0: the line search drives the first fastCm at LINE_APPROACH_DUTY (ramped), the rest at
// LINE_SEARCH_DUTY. The line check runs the whole time.
LineModeResult runLineMode(bool finishMarker, bool (*abortCheck)() = nullptr, float fastCm = 0.0f);
const char    *lineModeResultName(LineModeResult r);
// Where the last line search first saw the line, in cm from where the search started
// (-1 = not found). The fast run saves it to drive most of that distance faster.
float          lineSearchFoundCm();

// ---- Phase timer: where the time goes around the special cells ----
// phaseBegin() at the start of line mode; phaseMark(name) when a phase ends (prints
// "TIME name +dt ms (t ms)" on Serial); phasePrint() = every phase in one line.
void phaseBegin();
void phaseMark(const __FlashStringHelper *name);
void phasePrint(Print &out);

#endif // LINE_FOLLOWER_H
