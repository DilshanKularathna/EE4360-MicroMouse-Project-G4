#ifndef STATUS_LED_H
#define STATUS_LED_H

#include <Arduino.h>

// External status LED (config.h PIN_STATUS_LED, 220 ohm resistor to GND).
// ledSignal() starts a blink pattern and returns at once: a timer interrupt (Timer5 overflow,
// ~490 Hz) runs the pattern, so it also works while the robot rolls (flow runs) or waits.
// The LED is always OFF when no pattern is running. A new ledSignal() restarts the pattern.
// Call ledBegin() first in setup(): until then the pin floats and can pick up noise from the
// motor and ultrasonic wires next to it. (ledSignal() calls it too if it was forgotten.)

void ledBegin();
void ledSignal(uint8_t blinks = 3);

#endif // STATUS_LED_H
