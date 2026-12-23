// A serial port on two other pins: the robot's one serial port too.
#pragma once
#include <Arduino.h>
struct SoftwareSerial : HardwareSerial {
  SoftwareSerial(int, int, bool = false) {}
  void listen(void) {}
};
