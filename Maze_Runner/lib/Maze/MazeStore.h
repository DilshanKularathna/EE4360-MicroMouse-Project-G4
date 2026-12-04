#ifndef MAZE_STORE_H
#define MAZE_STORE_H

#include "Maze.h"

// Saves the finished map in EEPROM so it survives a reset or power off.
// Layout at each slot address: magic (2 bytes), version, MazeData, checksum.
//
// Two slots, so the two mazes of the full run do not overwrite each other:
//   MAZE_SLOT_MAIN  (0)  the main (9x9) maze - used by mapping, goal runs and OTG goal runs
//   MAZE_SLOT_SMALL (1)  the small 4x4 maze before the line section (lib/Mission)
// The OTG run log sits between them (OTG_LOG_ADDR 128, lib/OtgTurn/OtgLogStore.cpp).

const int MAZE_EEPROM_ADDR       = 0;      // slot 0
const int MAZE_EEPROM_ADDR_SMALL = 3584;   // slot 1 (last 512 bytes of the Mega's 4 KB)

enum MazeSlot : uint8_t { MAZE_SLOT_MAIN = 0, MAZE_SLOT_SMALL = 1 };

bool mazeSave(const Maze &maze, uint8_t slot = MAZE_SLOT_MAIN);   // false = read-back check failed
bool mazeLoad(Maze &maze, uint8_t slot = MAZE_SLOT_MAIN);         // false = no valid map (maze unchanged)
void mazeErase(uint8_t slot = MAZE_SLOT_MAIN);                    // forget the stored map

#endif // MAZE_STORE_H
