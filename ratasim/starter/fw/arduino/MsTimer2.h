// The MsTimer2 library: a function called every so many milliseconds.
#pragma once
#include "TimerOne.h"
namespace MsTimer2 {
inline unsigned long every_ms = 1;
inline void (*f)(void) = nullptr;
inline void set(unsigned long ms, void (*isr)(void)) { every_ms = ms, f = isr; }
inline void start(void) { sim_every(1, every_ms * 1000000ull, f); }
inline void stop(void) { sim_every(1, every_ms * 1000000ull, nullptr); }
}
