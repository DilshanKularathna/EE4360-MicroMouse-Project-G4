#include "Maze.h"
#include <string.h>

void Maze::reset(uint8_t size) {
    if (size < 1) size = 1;
    if (size > MAZE_MAX_SIZE) size = MAZE_MAX_SIZE;

    memset(&d, 0, sizeof(d));
    d.size = size;
    d.goal = MAZE_NO_CELL;

    for (uint8_t cell = 0; cell < cellCount(); cell++)
        for (uint8_t dir = 0; dir < 4; dir++)
            if (neighbour(cell, dir) == MAZE_NO_CELL) setWall(cell, dir, true);
}

uint8_t Maze::neighbour(uint8_t cell, uint8_t dir) const {
    uint8_t x = xOf(cell);
    uint8_t y = yOf(cell);
    switch (dir) {
        case DIR_NORTH: return (y + 1 < d.size) ? cell + d.size : MAZE_NO_CELL;
        case DIR_EAST:  return (x + 1 < d.size) ? cell + 1      : MAZE_NO_CELL;
        case DIR_SOUTH: return (y > 0)          ? cell - d.size : MAZE_NO_CELL;
        default:        return (x > 0)          ? cell - 1      : MAZE_NO_CELL;
    }
}

void Maze::record(uint8_t cell, uint8_t dir, bool present) {
    d.walls[cell] |= (16 << dir);
    if (present) d.walls[cell] |= (1 << dir);
    else         d.walls[cell] &= ~(1 << dir);
}

void Maze::setWall(uint8_t cell, uint8_t dir, bool present) {
    uint8_t other = neighbour(cell, dir);
    if (other == MAZE_NO_CELL) present = true;

    record(cell, dir, present);
    if (other != MAZE_NO_CELL) record(other, dirBack(dir), present);
}

void Maze::setVisited(uint8_t cell) {
    d.visited[cell / 8] |= (1 << (cell % 8));
}

bool Maze::isVisited(uint8_t cell) const {
    return d.visited[cell / 8] & (1 << (cell % 8));
}

uint8_t Maze::visitedCount() const {
    uint8_t count = 0;
    for (uint8_t cell = 0; cell < cellCount(); cell++)
        if (isVisited(cell)) count++;
    return count;
}
