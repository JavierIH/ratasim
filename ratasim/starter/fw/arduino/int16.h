// An AVR's int, 16 bits, in the sketch's files (the Makefile includes this before each; not with a wiring.h that says
// board(...): a 32-bit one). A register pair read into an int has its sign, and a count overflows where it does on the
// robot; not what is computed between ints (a * b is 32 bits here), nor "long int": write long.
#pragma once
#include <Arduino.h>
#include "EEPROM.h"
#include "MsTimer2.h"
#include "SoftwareSerial.h"
#include "Wire.h"
#include "util/atomic.h"
#define int short
