// The I2C bus: an MPU-6050 on it, if wiring.h says so (mpu6050()); any other address does not answer.
#pragma once
#include <Arduino.h>
class TwoWire : public Stream {
 public:
  void begin(int = 0, int = 0, uint32_t hz = 0) { if (hz) setClock(hz); }
  void end(void) {}
  void setClock(uint32_t hz) { byte_ns = 9000000000ull / hz; }
  void beginTransmission(uint8_t address) { to = address, n = 0; }
  uint8_t endTransmission(uint8_t stop = 1);
  uint8_t requestFrom(uint8_t address, size_t count, uint8_t stop = 1);
  uint8_t requestFrom(int address, int count, int stop = 1) {
    return requestFrom((uint8_t)address, (size_t)count, (uint8_t)stop);
  }
  size_t write(uint8_t c) override { return n < sizeof(out) ? out[n++] = c, 1 : 0; }
  using Print::write;
  size_t write(int c) { return write((uint8_t)c); }
  int available(void) override { return (int)(in_n - in_i); }
  int read(void) override { return in_i < in_n ? in[in_i++] : -1; }
  int peek(void) override { return in_i < in_n ? in[in_i] : -1; }

 private:
  uint8_t to = 0, out[32], in[256];
  size_t n = 0, in_n = 0, in_i = 0;
  uint64_t byte_ns = 90000;         // 100 kHz
};
extern TwoWire Wire;
