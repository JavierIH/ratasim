// Forced into every file of the PORTed firmware (Makefile: -include msim.h). Its code waits in bare loops on what
// its interrupts change (motorsStopAt's `while (!done)`, waitForClick's `while (buttonReleased()) {}`), as on its
// chip, where the interrupts come in the middle of them: here every `while` and `for` takes a pass of its chip
// (mchip.cpp: msim_pass), its files unchanged. Its inline AVR assembly (getFreeRam's cli and sei) is nothing on the
// host. The C and C++ library's headers come first, so their own loops are left as they are.
#ifndef MSIM_H
#define MSIM_H

#include <ctype.h>
#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#ifdef __cplusplus
#include <string>         // ratasim/arduino/WString.h's
#endif

void msim_pass(void);

#ifndef MSIM_NO_WHILE       // mouse.cpp: a variable declared in a while's condition (pathExpand), which this cannot
#define while(...) while (msim_pass(), (__VA_ARGS__))      // wrap; its loops wait in motion.cpp's, which take the time
#endif
#define for(...) for (__VA_ARGS__) if (msim_pass(), 0) {} else
#define asm(...)

#endif
