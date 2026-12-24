// Forced into each of the project's files (Makefile: -include pass.h). A firmware waits for what its interrupts
// change in bare loops (`while (!flag) {}`), where on its chip the interrupt comes in the middle of them. Here time
// passes in each pass of each loop (../cube.cpp: cube_pass), so that it comes.
#ifndef RATASIM_CUBE_PASS_H
#define RATASIM_CUBE_PASS_H
#ifdef __cplusplus
#include <math.h>        // before a declaration of its functions of the project's own
extern "C" void cube_pass(void);
constexpr inline void cube_step(void) {
  if (!__builtin_is_constant_evaluated()) cube_pass();          // a loop its compiler runs takes none
}
#else
void cube_pass(void);
#define cube_step cube_pass
#endif
#define while(...) while (cube_step(), (__VA_ARGS__))
#define for(...) for (__VA_ARGS__) if (cube_step(), 0) {} else
#endif
