// A simulated chip's core, every robot's that includes it: the firmware's main() in a coroutine, the simulator's
// millisecond, its serial port's output. A robot's chip file (ratasim/ROBOT/fw/?chip.c) includes it once and adds
// what its firmware touches on its chip (GPIO, timers, ADC ...) and its sim_* functions for Python.
//
//   #define CORE_YIELD_CALLS 8         // main() gives back control every so many polls (core_poll), default 8
//   #define CORE_STACK_BYTES (1 << 20) // its stack, default 1 MiB
//   #include "core.h"                  // make: -I$(RATASIM)/chip
//
//   int xsim_boot(void) { return core_boot(); }          // main() started: it runs until it first waits
//   uint8_t xsim_step(void) {                            // one simulated millisecond:
//     if (core_state != CORE_RUNNING) return core_state;
//     core_tick++;
//     core_isr(sys_tick_handler);                        //   its interrupts (no yield inside them)
//     return core_resume();                              //   then main() until it waits again
//   }
//
// Time (the first model, most chips'): main() runs until it waits. A wait is a delay (core_wait_ms), or a loop that polls the clock or a flag:
// each of those functions calls core_poll(), and every CORE_YIELD_CALLS polls main() gives back control (a loop
// that polls must see time pass). Its computations take no simulated time. On a fault, a reset or the end of
// main(), core_halt(why) parks it for good: core_state says why. A crash of the firmware's (a bad pointer) or a loop
// that never waits is one too (guard.h), with where it was.
//
// Its serial port: core_tx_put(c) (its UART's data register, or printf through core_printf) fills a buffer that
// Python takes with core_tx_take (its xsim_uart_tx).
#ifndef RATASIM_CHIP_CORE_H
#define RATASIM_CHIP_CORE_H
#include <stdarg.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ucontext.h>
#include "guard.h"

#ifndef CORE_YIELD_CALLS
#define CORE_YIELD_CALLS 8
#endif
#ifndef CORE_STACK_BYTES
#define CORE_STACK_BYTES (1024 * 1024)
#endif
#ifndef CORE_MAIN
#define CORE_MAIN firmware_main
#endif
#ifndef CORE_TX_BYTES
#define CORE_TX_BYTES (1 << 16)
#endif
#ifndef CORE_PRINTF_BYTES
#define CORE_PRINTF_BYTES 512           // the longest line core_printf sends whole
#endif
enum { CORE_RUNNING = 0, CORE_RESET = 1, CORE_HALTED = 2, CORE_FAULT = 3, CORE_HUNG = 4 };

#ifdef __cplusplus
extern "C" int CORE_MAIN(void);
#else
extern int CORE_MAIN(void);
#endif

static ucontext_t core_sim_ctx, core_fw_ctx;
static char *core_stack;
static volatile uint32_t core_tick;     // simulated milliseconds since its boot
static uint8_t core_in_isr, core_state = CORE_RUNNING;
static unsigned core_calls;

// main() gives back control to the simulator, until its next millisecond.
static inline void core_yield(void) {
  core_calls = 0;
  swapcontext(&core_fw_ctx, &core_sim_ctx);
}

// A poll (of the clock, a flag): every CORE_YIELD_CALLS of them main() gives back control. Not in an interrupt.
static inline void core_poll(void) {
  if (!core_in_isr && ++core_calls >= CORE_YIELD_CALLS) core_yield();
}

// Parks the firmware for good (a fault, a reset, the end of main()): the simulator sees core_state.
__attribute__((noreturn)) static inline void core_halt(uint8_t why) {
  core_state = why;
  if (guard_in_isr && !guard_back) guard_leave();       // in an interrupt on the simulator's stack: out of it
  for (;;) core_yield();
}

// A delay of ms milliseconds, as HAL_Delay counts them (at least ms whole ones).
static inline void core_wait_ms(uint32_t ms) {
  const uint32_t start = core_tick;
  while (core_tick - start < ms + 1u) core_yield();
}

static void core_entry(void) {
  CORE_MAIN();
  core_halt(CORE_HALTED);
}

// Into the firmware until it waits again (or stops, or breaks); its state after.
static inline uint8_t core_go(void) {
  if (core_state >= CORE_FAULT) return core_state;      // its stack is not one to go on with
  guard_entries++;
  guard_back = &core_sim_ctx;
  swapcontext(&core_sim_ctx, &core_fw_ctx);
  guard_back = NULL;
  if (guard_why()) core_state = (uint8_t)guard_why();
  return core_state;
}

// entry (main(), or the chip's own: Arduino's setup() and loop()) made ready on its own stack, not yet run. 0 if
// its stack could not be had.
static inline int core_prepare(void (*entry)(void)) {
  core_stack = guard_stack(CORE_STACK_BYTES);
  if (!core_stack) return 0;
  guard_install();
  getcontext(&core_fw_ctx);
  core_fw_ctx.uc_stack.ss_sp = core_stack;
  core_fw_ctx.uc_stack.ss_size = CORE_STACK_BYTES;
  core_fw_ctx.uc_link = NULL;
  makecontext(&core_fw_ctx, entry, 0);
  return 1;
}

// main() started on its own stack: it runs until it first waits. 0 if its stack could not be had.
static inline int core_boot(void) {
  if (!core_prepare(core_entry)) return 0;
  core_go();
  return 1;
}

// An interrupt handler, as the chip calls it: main() does not yield inside it.
static inline void core_isr(void (*handler)(void)) {
  core_in_isr = 1;
  if (guard_back) handler();            // called from the firmware's own time (its stack)
  else if (!guard_isr(handler) && guard_why()) core_state = (uint8_t)guard_why();
  core_in_isr = 0;
}

// main() resumed until it waits again; its state after.
static inline uint8_t core_resume(void) { return core_go(); }

// ---- time by the chip's own clock (the other model: a chip whose work takes time) ----
// Its time in ns since it was switched on; what its calls cost on the chip moves it (the chip file's own advance(),
// with its events and interrupts in it), and when it passes what the simulator asked for, it yields:
//
//   int xsim_boot(void) { ...; return core_prepare(fw_entry); }     // fw_entry: core_in_fw = 1, then its code
//   uint8_t xsim_run_until(uint64_t t_ns) { return core_run_until(t_ns); }
static uint64_t core_now_ns, core_until_ns;
static uint8_t core_in_fw;

static inline void core_yield_if_due(void) {
  if (core_in_fw && core_now_ns >= core_until_ns) swapcontext(&core_fw_ctx, &core_sim_ctx);
}

// The firmware run until t_ns (or it stops); its state after.
static inline uint8_t core_run_until(uint64_t t_ns) {
  if (core_state != CORE_RUNNING) return core_state;
  core_until_ns = t_ns;
  return core_now_ns < core_until_ns ? core_go() : core_state;
}

// ---- its serial port's output ----
static char core_tx[CORE_TX_BYTES];
static uint32_t core_tx_len;

static inline void core_tx_put(char c) {
  if (core_tx_len < sizeof(core_tx)) core_tx[core_tx_len++] = c;
}

static inline int core_vprintf(const char *fmt, va_list ap) {
  char b[CORE_PRINTF_BYTES];
  int n = vsnprintf(b, sizeof(b), fmt, ap);
  for (int i = 0; i < n && i < (int)sizeof(b) - 1; i++) core_tx_put(b[i]);
  return n;
}

static inline int core_printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  int n = core_vprintf(fmt, ap);
  va_end(ap);
  return n;
}

// What it sent since the last call, up to size bytes (the rest kept for the next).
static inline uint32_t core_tx_take(char *buffer, uint32_t size) {
  uint32_t n = core_tx_len < size ? core_tx_len : size;
  memcpy(buffer, core_tx, n);
  memmove(core_tx, core_tx + n, core_tx_len - n);
  core_tx_len -= n;
  return n;
}
#endif
