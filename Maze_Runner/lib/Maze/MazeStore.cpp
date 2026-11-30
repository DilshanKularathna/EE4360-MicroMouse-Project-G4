#include "MazeStore.h"
#include <EEPROM.h>

static const uint16_t MAZE_MAGIC   = 0x4D5A;   // "MZ"
static const uint8_t  MAZE_VERSION = 1;        // change when MazeData changes

struct StoredMaze {
    uint16_t magic;
    uint8_t  version;
    MazeData data;
    uint8_t  checksum;
};

static uint8_t checksumOf(const MazeData &m) {
    const uint8_t *p = (const uint8_t *)&m;
    uint8_t sum = 0x5A;
    for (size_t i = 0; i < sizeof(MazeData); i++) sum = (uint8_t)((sum << 1) | (sum >> 7)) ^ p[i];
    return sum;
}

static bool valid(const StoredMaze &s) {
    return s.magic == MAZE_MAGIC && s.version == MAZE_VERSION &&
           s.data.size >= 1 && s.data.size <= MAZE_MAX_SIZE &&
           s.checksum == checksumOf(s.data);
}

bool mazeSave(const Maze &maze) {
    StoredMaze s;
    s.magic    = MAZE_MAGIC;
    s.version  = MAZE_VERSION;
    s.data     = maze.data();
    s.checksum = checksumOf(s.data);
    EEPROM.put(MAZE_EEPROM_ADDR, s);   // put() only rewrites bytes that changed

    StoredMaze back;
    EEPROM.get(MAZE_EEPROM_ADDR, back);
    return valid(back) && back.checksum == s.checksum;
}

bool mazeLoad(Maze &maze) {
    StoredMaze s;
    EEPROM.get(MAZE_EEPROM_ADDR, s);
    if (!valid(s)) return false;
    maze.load(s.data);
    return true;
}

void mazeErase() {
    EEPROM.update(MAZE_EEPROM_ADDR, 0xFF);       // breaks the magic: no valid map any more
    EEPROM.update(MAZE_EEPROM_ADDR + 1, 0xFF);
}
