// The firmware watched while it runs: a crash of its (a bad pointer, a division by zero, an abort(), its stack run
// over) or a loop that never waits comes back to the simulator as a state, with where it was, instead of ending the
// whole program with no word or hanging it for ever. Every chip has it through core.h; one with its own scheduler
// (KERISE's) includes it and uses it as core.h does:
//
//   guard_install();                       // at its boot
//   stack = guard_stack(bytes);            // the firmware's: a page under it that faults when it runs over
//   guard_back = &sim_ctx;                 // into the firmware
//   swapcontext(&sim_ctx, &fw_ctx);
//   guard_back = NULL;                     // out of it: waited, or broken (guard_why: GUARD_FAULT, GUARD_HUNG)
//
// Python reads guard_why, guard_signal, guard_pcs (ratasim/fwlib.py: FirmwareLib.why(), with its function and line).
// Signals: a fault is the thread's own; the hang is counted by a timer of the process's computing time (1 s ticks,
// GUARD_HANG_S of them, or the environment's RATASIM_HANG_S, in one entry to the firmware). Handlers of other firmwares in the same process (a race's) and
// any before them are called when the fault is not this one's.
#ifndef RATASIM_CHIP_GUARD_H
#define RATASIM_CHIP_GUARD_H
#include <execinfo.h>
#include <pthread.h>
#include <setjmp.h>
#include <signal.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mman.h>
#include <sys/time.h>
#include <ucontext.h>
#include <unistd.h>

#ifndef GUARD_HANG_S
#define GUARD_HANG_S 10                 // seconds of computing without waiting: longer than any firmware's here takes
#endif
#define GUARD_PCS 48
enum { GUARD_FAULT = 3, GUARD_HUNG = 4 };       // core.h's CORE_FAULT, CORE_HUNG

#ifdef __cplusplus
#define GUARD_API extern "C" __attribute__((visibility("default")))
#else
#define GUARD_API __attribute__((visibility("default")))
#endif

static ucontext_t *volatile guard_back;         // the firmware runs: where to leave it for (NULL: it does not)
static volatile sig_atomic_t guard_in_isr;      // an interrupt runs on the simulator's own stack (guard_isr)
static sigjmp_buf guard_isr_env;
static volatile unsigned guard_entries;         // entries to the firmware, and what the last tick saw of them
static unsigned guard_seen, guard_ticks, guard_hang_s = GUARD_HANG_S;
static volatile sig_atomic_t guard_tracing;
static pthread_t guard_thread;
static struct sigaction guard_old[65];
static char *guard_page;                        // the last stack's page that faults
static size_t guard_page_bytes;

static volatile int guard_why_v, guard_signal_v, guard_over_v, guard_n_v;
static void *guard_pcs_v[GUARD_PCS];

static void guard_leave(void) {
  guard_tracing = 0;
  if (guard_back) {
    ucontext_t *back = guard_back;
    guard_back = NULL;
    setcontext(back);                           // its signal mask with it
  }
  sigset_t set;
  sigemptyset(&set);
  const int sigs[] = {SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGABRT, SIGVTALRM};
  for (unsigned i = 0; i < sizeof sigs / sizeof *sigs; i++) sigaddset(&set, sigs[i]);
  pthread_sigmask(SIG_UNBLOCK, &set, NULL);
  guard_in_isr = 0;
  siglongjmp(guard_isr_env, 1);
}

static void guard_chain(int sig, siginfo_t *info, void *context) {
  const struct sigaction *old = &guard_old[sig];
  if (old->sa_flags & SA_SIGINFO) old->sa_sigaction(sig, info, context);
  else if (old->sa_handler != SIG_DFL && old->sa_handler != SIG_IGN) old->sa_handler(sig);
  else if (sig != SIGVTALRM) sigaction(sig, old, NULL);         // not a firmware's: it faults again, as without this
}

static void guard_handler(int sig, siginfo_t *info, void *context) {
  if (sig == SIGVTALRM) {
    if (!pthread_equal(pthread_self(), guard_thread)) {         // the process's timer, another thread's turn
      pthread_kill(guard_thread, sig);
      return;
    }
    if (!guard_back && !guard_in_isr) {
      guard_chain(sig, info, context);
      return;
    }
    if (guard_entries != guard_seen) {
      guard_seen = guard_entries, guard_ticks = 0;
      return;
    }
    if (++guard_ticks < guard_hang_s) return;
    guard_why_v = GUARD_HUNG;
  } else {
    if (guard_tracing) guard_leave();                           // its stack is broken too: no trace of it
    if (!guard_back && !guard_in_isr) {
      guard_chain(sig, info, context);
      return;
    }
    guard_why_v = GUARD_FAULT;
    const char *at = (const char *)info->si_addr;
    guard_over_v = sig == SIGSEGV && guard_page && at >= guard_page && at < guard_page + guard_page_bytes;
  }
  guard_signal_v = sig;
  guard_tracing = 1;
  guard_n_v = backtrace(guard_pcs_v, GUARD_PCS);
  guard_leave();
}

static void guard_install(void) {
  static char stack[1 << 16] __attribute__((aligned(16)));
  stack_t alt;
  memset(&alt, 0, sizeof alt);
  alt.ss_sp = stack, alt.ss_size = sizeof stack;
  sigaltstack(&alt, NULL);                      // its own stack: the firmware's may be the one that is full
  void *first[4];
  backtrace(first, 4);                          // it loads its library the first time: not in a handler
  guard_thread = pthread_self();
  const char *hang_s = getenv("RATASIM_HANG_S");
  if (hang_s && atoi(hang_s) > 0) guard_hang_s = (unsigned)atoi(hang_s);
  struct sigaction act;
  memset(&act, 0, sizeof act);
  act.sa_sigaction = guard_handler;
  act.sa_flags = SA_SIGINFO | SA_ONSTACK | SA_NODEFER | SA_RESTART;
  const int sigs[] = {SIGSEGV, SIGBUS, SIGFPE, SIGILL, SIGABRT, SIGVTALRM};
  for (unsigned i = 0; i < sizeof sigs / sizeof *sigs; i++) sigaction(sigs[i], &act, &guard_old[sigs[i]]);
  struct itimerval tick;
  memset(&tick, 0, sizeof tick);
  tick.it_interval.tv_sec = tick.it_value.tv_sec = 1;
  setitimer(ITIMER_VIRTUAL, &tick, NULL);
}

// A stack of bytes between two pages that fault (run over, or written past its start); NULL if it could not be had.
static char *guard_stack(size_t bytes) {
  const size_t page = (size_t)sysconf(_SC_PAGESIZE);
  char *p = (char *)mmap(NULL, bytes + 2 * page, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0);
  if (p == (char *)MAP_FAILED) return NULL;
  mprotect(p, page, PROT_NONE);
  mprotect(p + page + bytes, page, PROT_NONE);
  guard_page = p, guard_page_bytes = page;
  return p + page;
}

// An interrupt handler called on the simulator's stack: 0 if it broke.
static int guard_isr(void (*handler)(void)) {
  if (sigsetjmp(guard_isr_env, 0)) return 0;
  guard_entries++;
  guard_in_isr = 1;
  handler();
  guard_in_isr = 0;
  return 1;
}

// For Python: how it broke (0: it did not), its signal, whether its stack ran over, and the code's addresses, the
// innermost first (the handler's own among them).
GUARD_API int guard_why(void) { return guard_why_v; }
GUARD_API int guard_signal(void) { return guard_signal_v; }
GUARD_API int guard_overflow(void) { return guard_over_v; }
GUARD_API int guard_trace(uint64_t *pcs, int most) {
  int n = guard_n_v < most ? guard_n_v : most;
  for (int i = 0; i < n; i++) pcs[i] = (uint64_t)(uintptr_t)guard_pcs_v[i];
  return n;
}
#endif
