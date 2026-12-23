// The Arduino core for a sketch on the starter robot (wired.cpp): ratasim/arduino's, and what sketches use beyond it.
// C++'s own headers first: they do not take min() and max() as macros.
#pragma once
#include <algorithm>
#include <array>
#include <functional>
#include <map>
#include <queue>
#include <vector>
#include_next <Arduino.h>

typedef unsigned int word;
#define INTERNAL 3
#define IRAM_ATTR
#define ICACHE_RAM_ATTR
#define digitalPinToPinChangeInterrupt(p) (p)
#define isDigit isdigit
#define isAlpha isalpha

inline long map(long x, long a, long b, long c, long d) { return (x - a) * (d - c) / (b - a) + c; }
void randomSeed(unsigned long seed);
long random(long max);
long random(long min, long max);
unsigned long pulseIn(uint8_t pin, uint8_t level, unsigned long timeout_us = 1000000);
void analogReadResolution(int bits);
void analogWriteResolution(int bits);
inline void analogWriteFrequency(int, int = 0) {}
inline void tone(uint8_t, unsigned, unsigned long = 0) {}
inline void noTone(uint8_t) {}
// The ESP32's PWM: its channels (2.x), or its pins (3.x)
double ledcSetup(uint8_t channel, double hz, uint8_t bits);
void ledcAttachPin(uint8_t pin, uint8_t channel);
bool ledcAttach(uint8_t pin, uint32_t hz, uint8_t bits);
void ledcWrite(uint8_t channel_or_pin, uint32_t duty);

extern HardwareSerial Serial2;
