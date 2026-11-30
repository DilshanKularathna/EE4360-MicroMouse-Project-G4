#ifndef MAZE_STORE_H
#define MAZE_STORE_H

#include "Maze.h"

// Saves the finished map in EEPROM so it survives a reset or power off.
// Layout at MAZE_EEPROM_ADDR: magic (2 bytes), version, MazeData, checksum.

const int MAZE_EEPROM_ADDR = 0;

bool mazeSave(const Maze &maze);   // false = written but read-back check failed
bool mazeLoad(Maze &maze);         // false = no valid map stored (maze unchanged)
void mazeErase();                  // forget the stored map

#endif // MAZE_STORE_H
