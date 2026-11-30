#ifndef WHITE_CELL_H
#define WHITE_CELL_H

#include <Arduino.h>

// White special cell on the black maze floor, seen with the IR array (LineFollower sensors).
// Call lineBegin() once in setup() first.
//
// Two checks, either one is enough:
// 1. While driving: white under the array over WHITE_CELL_MOVE_CM in the second half of a
//    move. From half a cell on, the array (in front of the axle) is already over the cell the
//    robot is driving into, so the white belongs to that cell.
// 2. Standing on the cell centre: most of WHITE_CELL_READS readings are white.
// Values in include/config.h (WHITE_CELL_*).

void    whiteMoveReset();                // at the start of every straight move
void    whiteMoveUpdate(float moveCm);   // during the move, every few ms; moveCm = driven so far
float   whiteMoveCm();                   // white distance seen in the second half of the move

bool    whiteCellHere();                 // robot stopped: true = the floor here is white
uint8_t whiteLastCount();                // white sensors (0-8) in the last reading
uint8_t whiteLastReads();                // readings that were white in the last whiteCellHere()

#endif // WHITE_CELL_H
