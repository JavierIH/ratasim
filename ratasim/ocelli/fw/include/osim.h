// Forced into every file of Ocelli's firmware (Makefile: -include osim.h). Its main loop waits in bare loops on
// what its interrupts change (`while (length_run < length)`, `while (__HAL_TIM_GET_COUNTER(&htim2) < us)`), as on
// its chip, where the interrupts come in the middle of them: here every `while` and `for` takes a pass of its chip
// (ochip.c: osim_pass), its files unchanged. The C library's headers come first: their loops are left as they are.
#ifndef OSIM_H
#define OSIM_H

#include <math.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#undef M_PI           // its own: global.c's const float of that name (3.141592), as its ARM build has it

void osim_pass(void);

#define while(...) while (osim_pass(), (__VA_ARGS__))
#define for(...) for (__VA_ARGS__) if (osim_pass(), 0) {} else

#endif
