#include "WhiteCell.h"
#include "LineFollower.h"
#include "config.h"

static float   wCm       = 0.0f;    // white distance in this move (second half only)
static float   wLastCm   = 0.0f;    // distance at the previous update
static bool    wLastWhite = false;  // previous update was white
static uint8_t wCount    = 0;       // white sensors in the last reading
static uint8_t wReads    = 0;       // white readings in the last whiteCellHere()

static bool readWhite() {
    lineReadSensors();
    wCount = lineWhiteCount();
    return wCount >= WHITE_CELL_SENSORS;
}

void whiteMoveReset() {
    wCm        = 0.0f;
    wLastCm    = 0.0f;
    wLastWhite = false;
}

void whiteMoveUpdate(float moveCm) {
    bool white = readWhite();
    // Count only the stretch between two white readings, so one stray reading adds nothing
    if (white && wLastWhite && moveCm >= WHITE_CELL_FROM_CM && moveCm > wLastCm)
        wCm += moveCm - wLastCm;
    wLastWhite = white;
    wLastCm    = moveCm;
}

float whiteMoveCm() { return wCm; }

bool whiteCellHere() {
    wReads = 0;
    for (uint8_t i = 0; i < WHITE_CELL_READS; i++) {
        if (readWhite()) wReads++;
        delay(2);
    }
    return wReads * 2 > WHITE_CELL_READS;   // more than half
}

uint8_t whiteLastCount() { return wCount; }
uint8_t whiteLastReads() { return wReads; }
