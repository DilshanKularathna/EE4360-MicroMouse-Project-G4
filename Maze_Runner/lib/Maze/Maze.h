#ifndef MAZE_H
#define MAZE_H

#include <stdint.h>

// Wall map of one maze section. No hardware calls, so it can be tested
// without motors or sensors.
//
// A cell is an index: y * size + x. x grows to the East, y to the North,
// cell 0 is bottom-left. Directions: 0 = North, 1 = East, 2 = South, 3 = West
// (relative to the way the robot faced at the start).

const uint8_t MAZE_MAX_SIZE    = 9;
const uint8_t MAZE_MAX_CELLS   = MAZE_MAX_SIZE * MAZE_MAX_SIZE;
const uint8_t MAZE_NO_CELL     = 255;
const uint8_t MAZE_MASK_BYTES  = (MAZE_MAX_CELLS + 7) / 8;   // one bit per cell

inline void maskSet(uint8_t mask[], uint8_t cell)       { mask[cell / 8] |= (1 << (cell % 8)); }
inline bool maskHas(const uint8_t mask[], uint8_t cell) { return mask[cell / 8] & (1 << (cell % 8)); }

enum MazeDir : uint8_t { DIR_NORTH = 0, DIR_EAST = 1, DIR_SOUTH = 2, DIR_WEST = 3 };

inline uint8_t dirRight(uint8_t dir) { return (dir + 1) & 3; }
inline uint8_t dirBack(uint8_t dir)  { return (dir + 2) & 3; }
inline uint8_t dirLeft(uint8_t dir)  { return (dir + 3) & 3; }

// Everything that has to survive a power cycle (for saving to EEPROM).
struct MazeData {
    uint8_t size;
    uint8_t goal;                       // cell index, or MAZE_NO_CELL
    uint8_t walls[MAZE_MAX_CELLS];      // bits 0-3: wall present, bits 4-7: side has been sensed
    uint8_t visited[MAZE_MASK_BYTES];
};

class Maze {
public:
    void    reset(uint8_t size);        // forget everything; the outer walls are set

    uint8_t size() const      { return d.size; }
    uint8_t cellCount() const { return d.size * d.size; }
    uint8_t cellAt(uint8_t x, uint8_t y) const { return y * d.size + x; }
    uint8_t xOf(uint8_t cell) const { return cell % d.size; }
    uint8_t yOf(uint8_t cell) const { return cell / d.size; }
    uint8_t neighbour(uint8_t cell, uint8_t dir) const;   // MAZE_NO_CELL outside the maze

    // Records a sensed side in this cell AND in the cell on the other side.
    // The newest reading wins. Outer walls cannot be removed.
    void setWall(uint8_t cell, uint8_t dir, bool present);
    bool hasWall(uint8_t cell, uint8_t dir) const { return d.walls[cell] & (1 << dir); }
    bool isKnown(uint8_t cell, uint8_t dir) const { return d.walls[cell] & (16 << dir); }

    void    setVisited(uint8_t cell);
    bool    isVisited(uint8_t cell) const;
    uint8_t visitedCount() const;

    void    setGoal(uint8_t cell) { d.goal = cell; }
    uint8_t goal() const          { return d.goal; }

    const MazeData &data() const { return d; }
    void load(const MazeData &src) { d = src; }   // e.g. a map read back from EEPROM

private:
    void record(uint8_t cell, uint8_t dir, bool present);
    MazeData d;
};

#endif // MAZE_H
