// The pins' names, an Uno's and a Nano's. Every pin takes an interrupt (attachInterrupt's old 0 and 1: pins 2 and 3).
#pragma once
#ifndef LED_BUILTIN
#define LED_BUILTIN 13
#endif
enum { A0 = 14, A1, A2, A3, A4, A5, A6, A7 };
#define SDA A4
#define SCL A5
#define digitalPinToInterrupt(p) ((p) + 100)
