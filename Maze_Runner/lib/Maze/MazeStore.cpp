#include "MazeStore.h"
#include <EEPROM.h>
#include "EventLog.h"   // the run log writes EEPROM in the background: pause it here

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

static int slotAddr(uint8_t slot) {
    return slot == MAZE_SLOT_SMALL ? MAZE_EEPROM_ADDR_SMALL : MAZE_EEPROM_ADDR;
}
static_assert(MAZE_EEPROM_ADDR_SMALL + sizeof(StoredMaze) <= E2END + 1, "small-maze slot does not fit in EEPROM");

bool mazeSave(const Maze &maze, uint8_t slot) {
    const int addr = slotAddr(slot);
    StoredMaze s;
    s.magic    = MAZE_MAGIC;
    s.version  = MAZE_VERSION;
    s.data     = maze.data();
    s.checksum = checksumOf(s.data);
    elogHold();
    EEPROM.put(addr, s);   // put() only rewrites bytes that changed

    StoredMaze back;
    EEPROM.get(addr, back);
    elogRelease();
    return valid(back) && back.checksum == s.checksum;
}

bool mazeLoad(Maze &maze, uint8_t slot) {
    StoredMaze s;
    elogHold();
    EEPROM.get(slotAddr(slot), s);
    elogRelease();
    if (!valid(s)) return false;
    maze.load(s.data);
    return true;
}

void mazeErase(uint8_t slot) {
    const int addr = slotAddr(slot);
    elogHold();
    EEPROM.update(addr, 0xFF);       // breaks the magic: no valid map any more
    EEPROM.update(addr + 1, 0xFF);
    elogRelease();
}
