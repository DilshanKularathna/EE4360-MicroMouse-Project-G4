#include "EventLog.h"
#include <avr/eeprom.h>
#include <avr/interrupt.h>
#include <util/atomic.h>

// EEPROM area: after the main map slot, up to the small-maze slot (lib/Maze/MazeStore.h).
#define ELOG_ADDR   128
#define ELOG_END    3584
#define ELOG_SIZE   (ELOG_END - ELOG_ADDR)
#define ELOG_MAGIC0 'L'      // first two bytes: a log is here
#define ELOG_MAGIC1 'G'
#define ELOG_TEXT   (ELOG_ADDR + 2)

#define QUEUE_SIZE  160      // bytes waiting for the EEPROM (it writes ~290 bytes/s)

EventLog elog;

static bool              enabled  = false;
static volatile bool     started  = false;
static volatile uint16_t pos      = ELOG_TEXT;   // next EEPROM address to write
static volatile uint8_t  queue[QUEUE_SIZE];
static volatile uint8_t  qHead = 0, qTail = 0;   // write at head, ISR reads at tail
static volatile bool     termDone = true;        // 0 terminator written after the last byte
static volatile bool     held     = false;
static uint16_t          lost     = 0;           // bytes dropped (queue full)
static bool              lineStart = true;
static unsigned long     t0        = 0;

// One EEPROM byte write (EEPE must be clear; called with interrupts off)
static inline void eeWrite(uint16_t addr, uint8_t b) {
    EEAR = addr;
    EEDR = b;
    EECR |= _BV(EEMPE);
    EECR |= _BV(EEPE);
}

static inline void kick() {
    if (!held && started) EECR |= _BV(EERIE);   // EE_READY fires as soon as the EEPROM is free
}

ISR(EE_READY_vect) {
    if (qHead != qTail) {
        if (pos < ELOG_END - 1) {      // keep the last byte for the terminator
            eeWrite(pos, queue[qTail]);
            pos = pos + 1;
        }
        qTail = (qTail + 1) % QUEUE_SIZE;
        termDone = false;
    } else if (!termDone) {
        eeWrite(pos, 0);               // end of the text so far (overwritten by the next byte)
        termDone = true;
    } else {
        EECR &= ~_BV(EERIE);           // nothing to do
    }
}

static void push(uint8_t c) {
    uint8_t next = (qHead + 1) % QUEUE_SIZE;
    if (next == qTail && started && !held && (SREG & _BV(SREG_I))) {
        unsigned long t = micros();          // queue full: wait for the EEPROM (max 10 ms; a byte = 3.4 ms)
        while (next == qTail && micros() - t < 10000UL) {}
    }
    if (next == qTail) { lost++; return; }   // still full: drop
    queue[qHead] = c;
    qHead = next;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { kick(); }
}

size_t EventLog::write(uint8_t c) {
    if (!enabled) return 1;                   // before the start: queued, written from elogStart()
    if (lineStart && c != '\n' && started) {  // time stamp: seconds since the log started
        lineStart = false;
        char ts[10];
        snprintf(ts, sizeof(ts), "[%u] ", (unsigned)((millis() - t0) / 1000));
        for (char *p = ts; *p; p++) push(*p);
    }
    if (c == '\r') return 1;
    push(c);
    if (c == '\n') lineStart = true;
    return 1;
}

void elogEnable() { enabled = true; }

uint16_t elogFree() {
    if (!enabled || !started) return 0;
    uint16_t p, queued;
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        p      = pos;
        queued = (uint8_t)((qHead + QUEUE_SIZE - qTail) % QUEUE_SIZE);
    }
    uint16_t used = (p - ELOG_TEXT) + queued;
    uint16_t room = ELOG_END - 1 - ELOG_TEXT;   // the last byte is kept for the terminator
    return used >= room ? 0 : room - used;
}

void elogDisable() {
    if (!enabled) return;
    elogHold();
    enabled = false;
}

void elogHold() {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { held = true; }
    if (!started) { eeprom_busy_wait(); return; }   // nothing is written before the start
    // let the queue and the terminator drain (the ISR is the only writer)
    unsigned long start = millis();
    while ((qHead != qTail || !termDone) && millis() - start < 2000) {
        ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { EECR |= _BV(EERIE); }
    }
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { EECR &= ~_BV(EERIE); }
    eeprom_busy_wait();
}

void elogRelease() {
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) {
        held = false;
        if (qHead != qTail || !termDone) kick();
    }
}

void elogStart() {
    if (!enabled) return;
    if (started) {
        elog.println(F("--- hand signal ---"));
        return;
    }
    eeprom_busy_wait();
    eeprom_write_byte((uint8_t *)ELOG_ADDR, ELOG_MAGIC0);
    eeprom_write_byte((uint8_t *)(ELOG_ADDR + 1), ELOG_MAGIC1);
    eeprom_write_byte((uint8_t *)ELOG_TEXT, 0);
    pos      = ELOG_TEXT;              // lines queued before the start (e.g. the DIP setting) stay
    termDone = true;
    lost     = 0;
    t0       = millis();
    ATOMIC_BLOCK(ATOMIC_RESTORESTATE) { started = true; kick(); }
    elog.println(F("log started at the hand signal"));
}

bool elogDump() {
    eeprom_busy_wait();
    if (eeprom_read_byte((uint8_t *)ELOG_ADDR) != ELOG_MAGIC0 ||
        eeprom_read_byte((uint8_t *)(ELOG_ADDR + 1)) != ELOG_MAGIC1) {
        Serial.println(F("=== NO SAVED LOG ==="));
        return false;
    }
    Serial.println(F("=== SAVED LOG (last run, from EEPROM) ==="));
    uint16_t a = ELOG_TEXT;
    for (; a < ELOG_END; a++) {
        uint8_t c = eeprom_read_byte((uint8_t *)a);
        if (c == 0 || c == 0xFF) break;
        if (c == '\n' || (c >= 32 && c < 127)) Serial.write(c);
        else Serial.write('?');
    }
    Serial.println();
    if (a >= ELOG_END - 1) Serial.println(F("LOG FULL - the rest of the run was not saved"));
    Serial.print(F("(")); Serial.print(a - ELOG_TEXT); Serial.print(F(" of "));
    Serial.print(ELOG_SIZE - 3); Serial.println(F(" bytes used)"));
    Serial.println(F("=== END SAVED LOG ==="));
    return true;
}

// ---- Stack check ----
extern uint8_t _end;                 // end of the variables (no heap is used)
#define STACK_PAINT 0xC5

void elogStackPaint() {
    uint8_t *p = &_end;
    uint8_t *top = (uint8_t *)SP - 32;  // leave the current frames alone
    while (p < top) *p++ = STACK_PAINT;
}

uint16_t elogStackFree() {
    uint8_t *p = &_end;
    uint16_t n = 0;
    while (p < (uint8_t *)SP && *p == STACK_PAINT) { p++; n++; }
    return n;
}
