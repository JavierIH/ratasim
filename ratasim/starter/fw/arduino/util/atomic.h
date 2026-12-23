// avr-libc's ATOMIC_BLOCK: no interrupt inside it.
#pragma once
#include "../Arduino.h"
struct SimAtomic {
  uint8_t saved = SREG, once = 1;
  SimAtomic() { cli(); }
  ~SimAtomic() { SREG = saved; }
};
#define ATOMIC_RESTORESTATE 1
#define ATOMIC_FORCEON 2
#define ATOMIC_BLOCK(type) for (SimAtomic sim_atomic_; sim_atomic_.once; sim_atomic_.once = 0)
