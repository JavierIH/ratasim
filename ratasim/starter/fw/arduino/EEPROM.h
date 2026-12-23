// The ATmega328P's 1 kB of EEPROM: blank (0xFF) at each run's start.
#pragma once
#include <Arduino.h>
struct EEPROMClass {
  uint8_t cell[1024];
  EEPROMClass() { memset(cell, 0xFF, sizeof(cell)); }
  bool begin(size_t = 0) { return true; }       // the ESP32's
  bool commit(void) { return true; }
  uint16_t length(void) { return sizeof(cell); }
  uint8_t read(int i) { return i >= 0 && i < (int)sizeof(cell) ? cell[i] : 0xFF; }
  void write(int i, uint8_t v) { if (i >= 0 && i < (int)sizeof(cell)) cell[i] = v; }
  void update(int i, uint8_t v) { write(i, v); }
  uint8_t &operator[](int i) { return cell[i & 1023]; }
  template <typename T> T &get(int i, T &t) {
    if (i >= 0 && i + sizeof(T) <= sizeof(cell)) memcpy((void *)&t, cell + i, sizeof(T));
    return t;
  }
  template <typename T> const T &put(int i, const T &t) {
    if (i >= 0 && i + sizeof(T) <= sizeof(cell)) memcpy(cell + i, (const void *)&t, sizeof(T));
    return t;
  }
};
inline EEPROMClass EEPROM;
