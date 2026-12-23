// The TimerOne library: a function called every so many microseconds, and its PWM on pins 9 and 10.
#pragma once
#include <Arduino.h>
void sim_every(int which, uint64_t ns, void (*f)(void));      // wired.cpp's: 0 TimerOne's, 1 MsTimer2's
void sim_pwm(uint8_t pin, float duty);
struct TimerOne {
  unsigned long us = 1000000;
  void (*f)(void) = nullptr;
  void initialize(unsigned long period_us = 1000000) { setPeriod(period_us); }
  void setPeriod(unsigned long period_us) { us = period_us, sim_every(0, us * 1000ull, f); }
  void attachInterrupt(void (*isr)(void)) { f = isr, sim_every(0, us * 1000ull, f); }
  void attachInterrupt(void (*isr)(void), unsigned long period_us) { f = isr, setPeriod(period_us); }
  void detachInterrupt(void) { attachInterrupt(nullptr); }
  void pwm(uint8_t pin, unsigned duty) { sim_pwm(pin, (float)duty / 1023.0f); }
  void setPwmDuty(uint8_t pin, unsigned duty) { pwm(pin, duty); }
  void start(void) { sim_every(0, us * 1000ull, f); }
  void stop(void) { sim_every(0, us * 1000ull, nullptr); }
};
inline TimerOne Timer1;
