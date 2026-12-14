#include "StatusLed.h"
#include "config.h"

#ifndef STATUS_LED_ON_MS
#define STATUS_LED_ON_MS  150
#endif
#ifndef STATUS_LED_OFF_MS
#define STATUS_LED_OFF_MS 150
#endif

static volatile uint8_t       blinksLeft = 0;      // blinks still to finish (the lit one included)
static volatile bool          lit        = false;
static volatile unsigned long changeAt   = 0;      // millis() of the next on/off change
static bool                   ready      = false;

// Timer5 is only used by Arduino for PWM on pins 44-46 (nothing here uses them for PWM); its
// overflow interrupt is free. init() already runs it (prescaler 64, phase correct): ~490 Hz.
ISR(TIMER5_OVF_vect) {
    if (blinksLeft == 0) return;
    if ((long)(millis() - changeAt) < 0) return;
    if (lit) {
        digitalWrite(PIN_STATUS_LED, LOW);
        lit = false;
        blinksLeft--;
        changeAt = millis() + STATUS_LED_OFF_MS;
    } else {
        digitalWrite(PIN_STATUS_LED, HIGH);
        lit = true;
        changeAt = millis() + STATUS_LED_ON_MS;
    }
}

void ledBegin() {
    if (ready) return;
    digitalWrite(PIN_STATUS_LED, LOW);
    pinMode(PIN_STATUS_LED, OUTPUT);
    TIMSK5 |= _BV(TOIE5);
    ready = true;
}

void ledSignal(uint8_t blinks) {
    ledBegin();
    if (blinks == 0) return;
    noInterrupts();
    blinksLeft = blinks;
    lit        = true;
    digitalWrite(PIN_STATUS_LED, HIGH);
    changeAt   = millis() + STATUS_LED_ON_MS;
    interrupts();
}
