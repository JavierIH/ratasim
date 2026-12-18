// the MMkit's Arduino Leonardo: its pins, for the shared Arduino core (ratasim/arduino/Arduino.h).
#pragma once
// The Leonardo's pins: D0..D13, D17 (its RX LED), A0..A5 (18..23)
#define LED_BUILTIN 13
#define A0 18
#define A1 19
#define A2 20
#define A3 21
#define A4 22
#define A5 23
#define digitalPinToInterrupt(p) ((p) == 3 ? 0 : ((p) == 2 ? 1 : ((p) == 0 ? 2 : ((p) == 1 ? 3 : -1))))
