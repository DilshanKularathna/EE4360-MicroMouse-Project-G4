#ifndef EVENT_LOG_H
#define EVENT_LOG_H

#include <Arduino.h>

// Short run log kept in EEPROM, so a run made without the USB cable can be read afterwards.
//
// Only the key events are written (cells and their walls, special / white cell, stage results,
// centring, stops): the EEPROM is small (ELOG_SIZE bytes) and slow (3.4 ms a byte). Bytes go out
// in the background from an interrupt, so logging never stalls a move. When the log is full the
// rest of the run is not logged ("LOG FULL" at the end of the dump).
//
// The log starts at the FIRST hand signal after a reset (elogStart, called by
// waitForHandSignal) and keeps everything until the next reset: mapping, then any speed runs.
//
// Reading it: the firmware prints the saved log at start-up (elogDump). Plugging the USB cable in
// resets the board, so just run  powershell -File tools\dump_log.ps1  (or watch_serial.ps1).
//
// The area is shared with the on-the-go run log (lib/OtgTurn/OtgLogStore): do not elogEnable()
// in firmware that saves that log.

class EventLog : public Print {
public:
    size_t write(uint8_t c) override;
    using Print::write;
};
extern EventLog elog;

void elogEnable();     // this firmware keeps a log (call once in setup)
void elogDisable();    // stop logging for good (before something else writes this EEPROM area)
void elogStart();      // first call after reset: clears the log and starts it; later calls add a mark
void elogHold();       // finish pending log writes and pause (before any other EEPROM access)
void elogRelease();    // resume after elogHold()
bool elogDump();       // print the saved log; false = none
uint16_t elogFree();   // bytes still free in the log area (0 = log off or full)

// Stack check: elogStackPaint() first thing in setup(); elogStackFree() = the smallest gap there
// has been between the stack and the variables (bytes). Near 0 = memory ran out.
void     elogStackPaint();
uint16_t elogStackFree();

#endif // EVENT_LOG_H
