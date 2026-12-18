// UKMARSBOT's Arduino Nano: its pins, for the shared Arduino core (ratasim/arduino/Arduino.h).
#pragma once
// The Nano's pins: D0..D13, A0..A7 (14..21); external interrupts INT0, INT1 on D2, D3
#define LED_BUILTIN 13
#define A0 14
#define A1 15
#define A2 16
#define A3 17
#define A4 18
#define A5 19
#define A6 20
#define A7 21
#define digitalPinToInterrupt(p) ((p) == 2 ? 0 : ((p) == 3 ? 1 : -1))
