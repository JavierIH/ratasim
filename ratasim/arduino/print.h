// Print's numbers, as the Arduino core writes them: included once, by the chip file of each robot on this core.
#pragma once
#include "Arduino.h"

static size_t print_number(Print &p, unsigned long v, int base, bool negative) {
  char b[72], *s = b + sizeof(b) - 1;
  *s = 0;
  if (base < 2) base = 10;
  do {
    const int d = (int)(v % base);
    *--s = (char)(d < 10 ? '0' + d : 'A' + d - 10);
    v /= base;
  } while (v);
  if (negative) *--s = '-';
  return p.write(s);
}
size_t Print::print(long v, int base) {
  if (base == 10 && v < 0) return print_number(*this, (unsigned long)(-v), 10, true);
  if (base != 10) v = (long)(uint32_t)v;       // as on the chip: 32-bit longs
  return print_number(*this, (unsigned long)v, base, false);
}
size_t Print::print(unsigned long v, int base) { return print_number(*this, v, base, false); }
size_t Print::print(double v, int digits) {   // as Arduino's Print::printFloat
  if (isnan(v)) return write("nan");
  if (isinf(v)) return write("inf");
  if (v > 4294967040.0 || v < -4294967040.0) return write("ovf");
  char b[64];
  snprintf(b, sizeof(b), "%.*f", digits, v);
  return write(b);
}
