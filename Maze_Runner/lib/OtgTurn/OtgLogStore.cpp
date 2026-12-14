#include <EEPROM.h>
#include "OtgLogStore.h"
#include "OtgInternal.h"
#include "Maze.h"
#include "MazeStore.h"   // MAZE_EEPROM_ADDR: the log must stay clear of the saved map

#define OTG_LOG_ADDR 128
#define REASON_LEN   48

static const uint16_t LOG_MAGIC   = 0x4C4F;   // "LO"
static const uint8_t  LOG_VERSION = 6;        // change when a stored struct changes
enum { KIND_TURN = 1, KIND_ROUTE = 2 };

struct LogHeader {
    uint16_t magic;
    uint8_t  version;
    uint8_t  kind;
    uint16_t runNo;
    uint16_t nSamples;
    int8_t   dir;
    char     reason[REASON_LEN];
};

#define RESULT_ADDR  (OTG_LOG_ADDR + sizeof(LogHeader))
#define RESULT_MAX   (sizeof(OtgRouteResult) > sizeof(OtgResult) ? sizeof(OtgRouteResult) : sizeof(OtgResult))
#define SAMPLES_ADDR (RESULT_ADDR + RESULT_MAX)
static_assert(SAMPLES_ADDR + OTG_MAX_SAMPLES * sizeof(OtgSample) <= E2END + 1, "run log does not fit in EEPROM");
static_assert(OTG_LOG_ADDR >= MAZE_EEPROM_ADDR + 4 + sizeof(MazeData), "run log overlaps the saved map");
static_assert(SAMPLES_ADDR + OTG_MAX_SAMPLES * sizeof(OtgSample) <= MAZE_EEPROM_ADDR_SMALL, "run log overlaps the small-maze map slot");

static char reasonBuf[REASON_LEN];

static void writeBytes(int addr, const void *src, size_t n) {
    const uint8_t *p = (const uint8_t *)src;
    for (size_t i = 0; i < n; i++) EEPROM.update(addr + i, p[i]);   // only changed bytes are written
}

static void readBytes(int addr, void *dst, size_t n) {
    uint8_t *p = (uint8_t *)dst;
    for (size_t i = 0; i < n; i++) p[i] = EEPROM.read(addr + i);
}

static void save(uint8_t kind, int8_t dir, const void *result, size_t size, const char *reason) {
    pinMode(LED_BUILTIN, OUTPUT);
    digitalWrite(LED_BUILTIN, HIGH);
    unsigned long t = millis();
    Serial.println(F("Saving the run to EEPROM - keep the power on until the LED goes off..."));

    otgLogFinish();   // ring buffer -> time order
    LogHeader h;
    readBytes(OTG_LOG_ADDR, &h, sizeof(h));
    uint16_t run = (h.magic == LOG_MAGIC && h.version == LOG_VERSION) ? h.runNo + 1 : 1;

    memset(&h, 0, sizeof(h));
    h.magic    = 0xFFFF;                     // not valid until everything is written
    h.version  = LOG_VERSION;
    h.kind     = kind;
    h.runNo    = run;
    h.nSamples = otgLogCount();
    h.dir      = dir;
    if (reason) strncpy(h.reason, reason, REASON_LEN - 1);
    writeBytes(OTG_LOG_ADDR, &h, sizeof(h));
    writeBytes(RESULT_ADDR, result, size);
    writeBytes(SAMPLES_ADDR, otgLogSamples(), h.nSamples * sizeof(OtgSample));
    uint16_t magic = LOG_MAGIC;
    writeBytes(OTG_LOG_ADDR, &magic, sizeof(magic));   // last: the log is now valid

    digitalWrite(LED_BUILTIN, LOW);
    Serial.print(F("Saved as run #")); Serial.print(run);
    Serial.print(F(" (")); Serial.print(h.nSamples); Serial.print(F(" samples) in "));
    Serial.print((millis() - t) / 1000.0f, 1); Serial.println(F(" s"));
}

void otgLogSaveTurn(const OtgResult &r, int8_t dir) {
    save(KIND_TURN, dir, &r, sizeof(r), r.aborted ? r.reason : nullptr);
}

void otgLogSaveRoute(const OtgRouteResult &r) {
    save(KIND_ROUTE, 0, &r, sizeof(r), r.aborted ? r.reason : nullptr);
}

bool otgLogDump() {
    LogHeader h;
    readBytes(OTG_LOG_ADDR, &h, sizeof(h));
    if (h.magic != LOG_MAGIC || h.version != LOG_VERSION || h.nSamples > OTG_MAX_SAMPLES ||
        (h.kind != KIND_TURN && h.kind != KIND_ROUTE)) {
        Serial.println(F("=== NO SAVED LOG ==="));
        return false;
    }
    memcpy(reasonBuf, h.reason, REASON_LEN);
    reasonBuf[REASON_LEN - 1] = 0;

    Serial.println();
    Serial.print(F("=== SAVED LOG run #")); Serial.print(h.runNo);
    Serial.println(h.kind == KIND_ROUTE ? F(" (goal run with on-the-go turns) ===")
                                        : F(" (on-the-go turn test) ==="));
    readBytes(SAMPLES_ADDR, otgLogSamples(), h.nSamples * sizeof(OtgSample));
    otgLogSetCount(h.nSamples);
    otgPrintLog();

    if (h.kind == KIND_ROUTE) {
        OtgRouteResult &r = otgRouteResultBuffer();   // the route's own result store (not in use yet)
        readBytes(RESULT_ADDR, &r, sizeof(r));
        r.reason = reasonBuf;
        otgPrintRouteResult(r);
    } else {
        OtgResult r;
        readBytes(RESULT_ADDR, &r, sizeof(r));
        r.reason = reasonBuf;
        otgPrintResult(r, h.dir);
    }
    otgLogReset();
    Serial.println(F("=== END SAVED LOG ==="));
    return true;
}
