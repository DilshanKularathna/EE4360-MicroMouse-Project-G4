#ifndef OTG_LOG_STORE_H
#define OTG_LOG_STORE_H

#include <Arduino.h>
#include "OtgTurn.h"
#include "OtgRoute.h"

// EEPROM copy of the LAST run, so a run made without the USB cable can be read afterwards.
// Stored from address OTG_LOG_ADDR (128) up; the saved maze map (address 0, ~100 bytes) is not
// touched. Saving takes up to ~12 s (EEPROM writes are slow): the built-in LED is on meanwhile,
// keep the power on until it goes off.
//
// Reading it: the sketch calls otgLogDump() at start-up, so plug the robot in and run
//   powershell -File tools\dump_log.ps1
// which resets the board, catches the dump and appends it to tools\serial_log.txt.

void otgLogSaveTurn(const OtgResult &r, int8_t dir);   // single-turn test
void otgLogSaveRoute(const OtgRouteResult &r);         // goal run
bool otgLogDump();   // prints the saved run (samples + result) between
                     // "=== SAVED LOG ..." and "=== END SAVED LOG ==="; false = nothing saved

#endif // OTG_LOG_STORE_H
