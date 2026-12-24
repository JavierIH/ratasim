// A Cortex-M's core as ST's device headers ask for it (they include core_cm4.h and the like: those here are this file),
// for a firmware that runs on a PC: its registers are variables (../cube.cpp keeps them up to date), its instructions
// functions. The device header has defined IRQn_Type and __NVIC_PRIO_BITS before it.
#ifndef RATASIM_CUBE_CORE_H
#define RATASIM_CUBE_CORE_H
#include <stdint.h>
#include <string.h>

#ifdef __cplusplus
extern "C" {
#define __I volatile
#else
#define __I volatile const
#endif
#define __O volatile
#define __IO volatile
#define __IM volatile const
#define __OM volatile
#define __IOM volatile
#ifndef __STATIC_INLINE
#define __STATIC_INLINE static inline
#endif
#ifndef __STATIC_FORCEINLINE
#define __STATIC_FORCEINLINE static inline
#endif
#define __INLINE inline
#ifndef __ASM
#define __ASM __asm__
#endif
#ifndef __WEAK
#define __WEAK __attribute__((weak))
#endif
#ifndef __PACKED
#define __PACKED __attribute__((packed))
#endif
#ifndef __ALIGNED
#define __ALIGNED(x) __attribute__((aligned(x)))
#endif
#ifndef __NO_RETURN
#define __NO_RETURN __attribute__((noreturn))
#endif
#ifndef __USED
#define __USED __attribute__((used))
#endif
#ifndef __UNUSED
#define __UNUSED __attribute__((unused))
#endif
#ifndef __RESTRICT
#define __RESTRICT __restrict
#endif
#ifndef __COMPILER_BARRIER
#define __COMPILER_BARRIER() __asm__ volatile("" ::: "memory")
#endif

typedef struct { __IO uint32_t CTRL, LOAD, VAL; __I uint32_t CALIB; } SysTick_Type;
typedef struct {
  __I uint32_t CPUID;
  __IO uint32_t ICSR, VTOR, AIRCR, SCR, CCR;
  __IO uint8_t SHP[12];
  __IO uint32_t SHCSR, CFSR, HFSR, DFSR, MMFAR, BFAR, AFSR, CPACR;
} SCB_Type;
typedef struct { __IO uint32_t ISER[16], ICER[16], ISPR[16], ICPR[16], IABR[16]; __IO uint8_t IP[256]; } NVIC_Type;
typedef struct { __IO uint32_t CTRL, CYCCNT, CPICNT, EXCCNT, SLEEPCNT, LSUCNT, FOLDCNT, PCSR, LAR; } DWT_Type;
typedef struct { __IO uint32_t DHCSR, DCRSR, DCRDR, DEMCR; } CoreDebug_Type;
typedef struct { __IO uint32_t PORT[32], TER, TPR, TCR; } ITM_Type;
typedef struct { __IO uint32_t FPCCR, FPCAR, FPDSCR; } FPU_Type;
extern SysTick_Type cube_systick;
extern SCB_Type cube_scb;
extern NVIC_Type cube_nvic;
extern DWT_Type cube_dwt;
extern CoreDebug_Type cube_coredebug;
extern ITM_Type cube_itm;
extern FPU_Type cube_fpu;
#define SysTick (&cube_systick)
#define SCB (&cube_scb)
#define NVIC (&cube_nvic)
#define DWT (&cube_dwt)
#define CoreDebug (&cube_coredebug)
#define DCB (&cube_coredebug)
#define ITM (&cube_itm)
#define FPU (&cube_fpu)
#define SysTick_CTRL_ENABLE_Msk 1UL
#define SysTick_CTRL_TICKINT_Msk 2UL
#define SysTick_CTRL_CLKSOURCE_Msk 4UL
#define SysTick_CTRL_COUNTFLAG_Msk 0x10000UL
#define SysTick_LOAD_RELOAD_Msk 0xFFFFFFUL
#define DWT_CTRL_CYCCNTENA_Msk 1UL
#define CoreDebug_DEMCR_TRCENA_Msk 0x1000000UL
#define DCB_DEMCR_TRCENA_Msk 0x1000000UL
#define SCB_SCR_SLEEPDEEP_Msk 4UL
#define SCB_SCR_SLEEPONEXIT_Msk 2UL
#define SCB_ICSR_PENDSVSET_Msk 0x10000000UL
#define SCB_AIRCR_VECTKEY_Pos 16U
#define SCB_AIRCR_SYSRESETREQ_Msk 4UL

// Its interrupts and its time (../cube.cpp)
void cube_mask(int masked);
int cube_masked(void);
void cube_wait(void);                           // until its next interrupt (WFI)
void cube_nop(void);
int cube_in_isr(void);
void cube_irq_enable(int irq, int on);
int cube_irq_enabled(int irq);
void cube_irq_pend(int irq, int on);
int cube_irq_pending(int irq);
void cube_irq_priority(int irq, uint32_t priority);
uint32_t cube_irq_priority_of(int irq);
uint32_t cube_systick_config(uint32_t ticks);
int cube_bsrr(void);                            // what was written to a port's BSRR or BRR, done (cube.py)
void cube_reset(void) __attribute__((noreturn));
int cube_print(int c);

__STATIC_INLINE void __disable_irq(void) { cube_mask(1); }
__STATIC_INLINE void __enable_irq(void) { cube_mask(0); }
__STATIC_INLINE uint32_t __get_PRIMASK(void) { return (uint32_t)cube_masked(); }
__STATIC_INLINE void __set_PRIMASK(uint32_t v) { cube_mask((int)(v & 1)); }
__STATIC_INLINE uint32_t __get_BASEPRI(void) { return 0; }
__STATIC_INLINE void __set_BASEPRI(uint32_t v) { (void)v; }
__STATIC_INLINE uint32_t __get_IPSR(void) { return (uint32_t)cube_in_isr(); }
__STATIC_INLINE uint32_t __get_CONTROL(void) { return 0; }
__STATIC_INLINE void __set_CONTROL(uint32_t v) { (void)v; }
__STATIC_INLINE uint32_t __get_MSP(void) { return 0; }
__STATIC_INLINE void __set_MSP(uint32_t v) { (void)v; }
__STATIC_INLINE uint32_t __get_FPSCR(void) { return 0; }
__STATIC_INLINE void __set_FPSCR(uint32_t v) { (void)v; }
__STATIC_INLINE void __NOP(void) { cube_nop(); }
__STATIC_INLINE void __WFI(void) { cube_wait(); }
__STATIC_INLINE void __WFE(void) { cube_wait(); }
__STATIC_INLINE void __SEV(void) {}
__STATIC_INLINE void __DSB(void) {}
__STATIC_INLINE void __ISB(void) {}
__STATIC_INLINE void __DMB(void) {}
#define __BKPT(value) ((void)(value))
__STATIC_INLINE uint32_t __REV(uint32_t v) { return __builtin_bswap32(v); }
__STATIC_INLINE uint32_t __REV16(uint32_t v) { return (v >> 8 & 0xFF00FFu) | (v & 0xFF00FFu) << 8; }
__STATIC_INLINE uint32_t __RBIT(uint32_t v) {
  uint32_t r = 0;
  for (int i = 0; i < 32; i++) r |= (v >> i & 1u) << (31 - i);
  return r;
}
#define __CLZ(v) ((uint8_t)((v) ? __builtin_clz(v) : 32))
#define __SSAT(v, bits) ((int32_t)((v) > (1 << ((bits) - 1)) - 1 ? (1 << ((bits) - 1)) - 1 \
                                   : (v) < -(1 << ((bits) - 1)) ? -(1 << ((bits) - 1)) : (v)))
#define __USAT(v, bits) ((uint32_t)((v) < 0 ? 0 : (v) > (1 << (bits)) - 1 ? (1 << (bits)) - 1 : (v)))
__STATIC_INLINE uint8_t __LDREXB(volatile uint8_t *p) { return *p; }
__STATIC_INLINE uint16_t __LDREXH(volatile uint16_t *p) { return *p; }
__STATIC_INLINE uint32_t __LDREXW(volatile uint32_t *p) { return *p; }
__STATIC_INLINE uint32_t __STREXB(uint8_t v, volatile uint8_t *p) { return *p = v, 0; }
__STATIC_INLINE uint32_t __STREXH(uint16_t v, volatile uint16_t *p) { return *p = v, 0; }
__STATIC_INLINE uint32_t __STREXW(uint32_t v, volatile uint32_t *p) { return *p = v, 0; }
__STATIC_INLINE void __CLREX(void) {}

__STATIC_INLINE void NVIC_SetPriorityGrouping(uint32_t g) { (void)g; }
__STATIC_INLINE uint32_t NVIC_GetPriorityGrouping(void) { return 3; }
__STATIC_INLINE uint32_t NVIC_EncodePriority(uint32_t g, uint32_t p, uint32_t s) { (void)g, (void)s; return p; }
__STATIC_INLINE void NVIC_EnableIRQ(IRQn_Type n) { cube_irq_enable(n, 1); }
__STATIC_INLINE void NVIC_DisableIRQ(IRQn_Type n) { cube_irq_enable(n, 0); }
__STATIC_INLINE uint32_t NVIC_GetEnableIRQ(IRQn_Type n) { return (uint32_t)cube_irq_enabled(n); }
__STATIC_INLINE void NVIC_SetPendingIRQ(IRQn_Type n) { cube_irq_pend(n, 1); }
__STATIC_INLINE void NVIC_ClearPendingIRQ(IRQn_Type n) { cube_irq_pend(n, 0); }
__STATIC_INLINE uint32_t NVIC_GetPendingIRQ(IRQn_Type n) { return (uint32_t)cube_irq_pending(n); }
__STATIC_INLINE void NVIC_SetPriority(IRQn_Type n, uint32_t p) { cube_irq_priority(n, p); }
__STATIC_INLINE uint32_t NVIC_GetPriority(IRQn_Type n) { return cube_irq_priority_of(n); }
__STATIC_INLINE void NVIC_SystemReset(void) { cube_reset(); }
__STATIC_INLINE uint32_t SysTick_Config(uint32_t ticks) { return cube_systick_config(ticks); }
__STATIC_INLINE uint32_t ITM_SendChar(uint32_t c) { return (uint32_t)cube_print((int)c); }
__STATIC_INLINE void SCB_EnableICache(void) {}
__STATIC_INLINE void SCB_DisableICache(void) {}
__STATIC_INLINE void SCB_InvalidateICache(void) {}
__STATIC_INLINE void SCB_EnableDCache(void) {}
__STATIC_INLINE void SCB_DisableDCache(void) {}
#define SCB_CleanDCache_by_Addr(address, bytes) ((void)(address), (void)(bytes))
#define SCB_InvalidateDCache_by_Addr(address, bytes) ((void)(address), (void)(bytes))
#define SCB_CleanInvalidateDCache_by_Addr(address, bytes) ((void)(address), (void)(bytes))

#ifdef __cplusplus
}
#endif
#endif
