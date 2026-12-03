// Ocelli's STM32F405RG (168 MHz) simulated: its main() in a coroutine on a clock of simulated time, its interrupts
// and the part of ST's HAL its firmware calls (include/stm32f4xx_hal.h), its peripherals as host memory:
//
//   SysTick    every millisecond: HAL's tick (HAL_Delay, HAL_GetTick), priority 15
//   TIM2       1 MHz, free running: its delay_us (its counter read as it runs, set to 0)
//   TIM4       1 MHz, its update every 250 counts (4 kHz): its sensors' interrupt (stm32f4xx_it.c), priority 0
//   TIM5       1 MHz, its update every 1000 counts (1 kHz): its control interrupt, priority 0 (after TIM4's when
//              both are due: the same priority does not preempt, the lower exception number goes first)
//   ADC1+DMA   its five channels scanned without end into its adc_raw[] (FL, L, R, FR, battery): each
//              phototransistor dark, or lit by its emitter once a scan (7 us at 21 MHz) has passed since its pin
//              went high; the battery through its divider (2/3)
//   SPI2       its two AS5055A encoders, 16-bit words (CS PC1 left, PC13 right): a frame's answer is the previous
//              frame's command's, its angle (12 bits a turn) where the previous frame ended
//   SPI3       its ICM-20649 (CS PD2): WHO_AM_I, PWR_MGMT_1, its gyro's z (+-500 dps, 65.5 an LSB, 1.125 kHz)
//   TIM1       its DRV8835's PWM (PHASE/ENABLE): CCR2 left, CCR4 right, of ARR + 1; its PHASE pins PA8 (left,
//              low forward) and PA10 (right, high forward). A channel stopped: ENABLE low, its outputs low: brake
//   GPIO       its LEDs (PC6..9), its emitters (PB11 FL, PB12 L, PA0 R, PA1 FR), its switches SW0, SW1, SW2 on
//              PB15, PB14, PB13 (pressed: low)
//
// Time passes where its firmware waits on the chip: in each pass of a loop (osim.h: osim_pass), in its HAL calls,
// in HAL_Delay. When it reaches an interrupt's time, the interrupt runs there, in the middle of what main() was
// doing; when it reaches what the simulator asked for, the firmware gives the time back to it (osim_run_until).
#define _GNU_SOURCE
#include <math.h>
#include <stdarg.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <ucontext.h>

#include "stm32f4xx_hal.h"

#define NEVER UINT64_MAX
#define PASS_NS 50ull                 // a loop's pass (a few cycles at 168 MHz)
#define CALL_NS 40ull                 // a HAL call that only reads or writes a register
#define SPI_CALL_NS 400ull            // a blocking SPI transfer's own time, besides its bits'
#define SPI_BIT_NS 190ull             // its SPI2 and SPI3 at 42 MHz / 8 (5.25 MHz)
#define UART_BYTE_NS 86806ull         // 10 bits at 115200 baud
#define ADC_SCAN_NS 7048ull           // its five conversions: 4 x (15 + 12) + (28 + 12) cycles at 21 MHz
#define SYSTICK_NS 1000000ull
#define GYRO_ODR_NS 888889ull         // 1.125 kHz
#define STACK_BYTES (8 << 20)
enum { OSIM_RUNNING = 0, OSIM_HALTED = 2 };

GPIO_TypeDef ksim_gpio[8];
TIM_TypeDef ksim_tim[7];
ADC_TypeDef ksim_adc1;
SPI_TypeDef ksim_spi[4];
USART_TypeDef ksim_usart2;
DMA_Stream_TypeDef ksim_dma2_stream0;
RCC_TypeDef ksim_rcc;
DWT_Type ksim_dwt;
CoreDebug_Type ksim_coredebug;
uint32_t SystemCoreClock = 168000000u;

extern int ocelli_main(void);
extern void SysTick_Handler(void);
extern void TIM4_IRQHandler(void);
extern void TIM5_IRQHandler(void);

// ---- Time, interrupts ----------------------------------------------------------------------------------------------
enum { IRQ_SYSTICK, IRQ_TIM4, IRQ_TIM5, EV_ADC, NIRQ };     // interrupts in their exception numbers' order; EV_ADC
static uint64_t now_ns, until_ns, next_check;                // is its ADC's scan, no interrupt
static uint64_t irq_at[NIRQ] = {NEVER, NEVER, NEVER, NEVER};
static uint8_t irq_pending[NIRQ], irq_on[NIRQ], irq_prio[NIRQ] = {15, 0, 0, 0};
static int running_prio = 256;              // 256: main()
static int irq_masked;
static volatile uint32_t uw_tick;
static ucontext_t sim_ctx, fw_ctx;
static char *fw_stack;
static uint8_t in_fw, state;

static uint64_t tim_base_cyc[7];            // each timer's count origin, in APB1's timers' clock's cycles (84 MHz)
static uint64_t cyc_now(void) { return now_ns * 21 / 250; }
static uint64_t cyc_to_ns(uint64_t c) { return (c * 250 + 20) / 21; }
static int tim_index(TIM_TypeDef *t) { return (int)(t - ksim_tim); }

static void tim_sync(int i) {
  TIM_TypeDef *t = &ksim_tim[i];
  if (!(t->CR1 & TIM_CR1_CEN)) return;
  uint64_t c = cyc_now();
  uint64_t ticks = c > tim_base_cyc[i] ? (c - tim_base_cyc[i]) / (t->PSC + 1) : 0;
  t->CNT = (uint32_t)(ticks % ((uint64_t)t->ARR + 1));
}

static void tim_schedule(int i) {
  int slot = i == 4 ? IRQ_TIM4 : IRQ_TIM5;
  TIM_TypeDef *t = &ksim_tim[i];
  if (!(t->CR1 & TIM_CR1_CEN) || !(t->DIER & TIM_DIER_UIE)) {
    irq_at[slot] = NEVER;
    return;
  }
  uint64_t period = ((uint64_t)t->PSC + 1) * ((uint64_t)t->ARR + 1);
  uint64_t c = cyc_now() - tim_base_cyc[i];
  irq_at[slot] = cyc_to_ns(tim_base_cyc[i] + (c / period + 1) * period);
}

static void recheck(void) {
  next_check = until_ns;
  for (int i = 0; i < NIRQ; i++)
    if (irq_at[i] < next_check) next_check = irq_at[i];
}

static void adc_scan(void);

// what has come due: pending (an interrupt's flag holds one, however many times it came while masked)
static void latch(void) {
  for (int i = 0; i < NIRQ; i++) {
    if (irq_at[i] > now_ns) continue;
    if (i == IRQ_SYSTICK) {
      irq_pending[i] = 1;
      while (irq_at[i] <= now_ns) irq_at[i] += SYSTICK_NS;
    } else if (i == EV_ADC) {
      irq_at[i] = NEVER;
      adc_scan();
    } else {
      irq_pending[i] = 1;
      ksim_tim[i == IRQ_TIM4 ? 4 : 5].SR |= TIM_SR_UIF;
      tim_schedule(i == IRQ_TIM4 ? 4 : 5);
    }
  }
}

static void run_irq(int i) {
  int saved = running_prio;
  running_prio = irq_prio[i];
  irq_pending[i] = 0;
  tim_sync(2);
  if (i == IRQ_SYSTICK) SysTick_Handler();
  else if (i == IRQ_TIM4) TIM4_IRQHandler();
  else TIM5_IRQHandler();
  running_prio = saved;
}

static void service(void) {
  for (;;) {
    latch();
    if (irq_masked) return;
    int best = -1;
    for (int i = 0; i < EV_ADC; i++)
      if (irq_pending[i] && irq_on[i] && irq_prio[i] < running_prio && (best < 0 || irq_prio[i] < irq_prio[best]))
        best = i;
    if (best < 0) return;
    run_irq(best);
  }
}

static void maybe_yield(void) {
  while (in_fw && now_ns >= until_ns) swapcontext(&fw_ctx, &sim_ctx);
}

static void checkpoint(void) {
  service();
  maybe_yield();
  recheck();
}

// time passes (what the chip spends); the interrupts that come in it run where they come
static void advance(uint64_t ns) {
  uint64_t end = now_ns + ns;
  for (;;) {
    if (now_ns >= next_check) checkpoint();
    if (now_ns >= end) break;
    now_ns = next_check < end ? next_check : end;
  }
  tim_sync(2);
}

void osim_pass(void) {
  now_ns += PASS_NS;
  if (now_ns >= next_check) checkpoint();
  tim_sync(2);
}

void __disable_irq(void) { irq_masked = 1; }
void __enable_irq(void) {
  irq_masked = 0;
  service();
  recheck();
}

// ---- Noise -----------------------------------------------------------------------------------------------------------
static uint64_t rng = 0x9E3779B97F4A7C15ull;
static double uniform(void) {
  rng ^= rng << 13;
  rng ^= rng >> 7;
  rng ^= rng << 17;
  return ((rng >> 11) + 0.5) / 9007199254740992.0;
}
static double gauss(void) { return sqrt(-2.0 * log(uniform())) * cos(2 * M_PI * uniform()); }

// ---- The world, from the simulator ----------------------------------------------------------------------------------
static struct { double angle, rate; uint64_t t0; } encoder[2];      // its magnet (rad), rad a ns: 0 left, 1 right
static double ir_signal[4], ir_dark[4] = {30, 30, 30, 30};         // ADC counts, its order: FL, L, R, FR
static double ir_noise = 2.0;
static double gyro_dps, gyro_noise_dps = 0.05;
static double battery_v = 3.9;
static int switch_pressed[3];                                      // SW0, SW1, SW2

// ---- GPIO -------------------------------------------------------------------------------------------------------------
static void gpio_changed(GPIO_TypeDef *port, uint16_t pins, uint32_t before);

void HAL_GPIO_Init(GPIO_TypeDef *port, GPIO_InitTypeDef *init) {
  for (int pin = 0; pin < 16; pin++) {
    if (!(init->Pin & (1u << pin))) continue;
    port->MODER = (port->MODER & ~(3u << 2 * pin)) | ((init->Mode & 3u) << 2 * pin);
    port->PUPDR = (port->PUPDR & ~(3u << 2 * pin)) | ((init->Pull & 3u) << 2 * pin);
  }
}
void HAL_GPIO_DeInit(GPIO_TypeDef *port, uint32_t pins) { (void)port, (void)pins; }
GPIO_PinState HAL_GPIO_ReadPin(GPIO_TypeDef *port, uint16_t pin) {
  advance(CALL_NS);
  if (port == GPIOB) {
    static const uint16_t sw[3] = {GPIO_PIN_15, GPIO_PIN_14, GPIO_PIN_13};
    for (int k = 0; k < 3; k++) port->IDR = (port->IDR & ~(uint32_t)sw[k]) | (switch_pressed[k] ? 0 : sw[k]);
  }
  return (port->IDR & pin) ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
void HAL_GPIO_WritePin(GPIO_TypeDef *port, uint16_t pins, GPIO_PinState s) {
  advance(CALL_NS);
  uint32_t before = port->ODR;
  if (s) port->ODR |= pins;
  else port->ODR &= ~(uint32_t)pins;
  gpio_changed(port, pins, before);
}
void HAL_GPIO_TogglePin(GPIO_TypeDef *port, uint16_t pins) {
  advance(CALL_NS);
  uint32_t before = port->ODR;
  port->ODR ^= pins;
  gpio_changed(port, pins, before);
}

// ---- Core, clocks, NVIC ---------------------------------------------------------------------------------------------
HAL_StatusTypeDef HAL_Init(void) {
  HAL_MspInit();
  irq_on[IRQ_SYSTICK] = 1;
  irq_at[IRQ_SYSTICK] = now_ns + SYSTICK_NS;
  recheck();
  return HAL_OK;
}
__attribute__((weak)) void HAL_MspInit(void) {}
void HAL_IncTick(void) { uw_tick++; }
uint32_t HAL_GetTick(void) {
  advance(CALL_NS / 2);
  return uw_tick;
}
void HAL_Delay(uint32_t ms) {
  uint32_t t0 = HAL_GetTick();
  uint32_t wait = ms < HAL_MAX_DELAY ? ms + 1 : ms;
  while (uw_tick - t0 < wait) advance(irq_at[IRQ_SYSTICK] > now_ns ? irq_at[IRQ_SYSTICK] - now_ns : PASS_NS);
}
static int irq_slot(IRQn_Type irq) {
  return irq == SysTick_IRQn ? IRQ_SYSTICK : irq == TIM4_IRQn ? IRQ_TIM4 : irq == TIM5_IRQn ? IRQ_TIM5 : -1;
}
void HAL_NVIC_SetPriority(IRQn_Type irq, uint32_t preempt, uint32_t sub) {
  (void)sub;
  int i = irq_slot(irq);
  if (i >= 0) irq_prio[i] = (uint8_t)preempt;
}
void HAL_NVIC_EnableIRQ(IRQn_Type irq) {
  int i = irq_slot(irq);
  if (i >= 0) irq_on[i] = 1;
}
void HAL_NVIC_DisableIRQ(IRQn_Type irq) {
  int i = irq_slot(irq);
  if (i >= 0) irq_on[i] = 0;
}
void HAL_NVIC_SetPriorityGrouping(uint32_t group) { (void)group; }
HAL_StatusTypeDef HAL_RCC_OscConfig(RCC_OscInitTypeDef *init) { (void)init; return HAL_OK; }
HAL_StatusTypeDef HAL_RCC_ClockConfig(RCC_ClkInitTypeDef *init, uint32_t latency) {
  (void)init, (void)latency;
  SystemCoreClock = 168000000u;
  return HAL_OK;
}
uint32_t HAL_RCC_GetHCLKFreq(void) { return SystemCoreClock; }
HAL_StatusTypeDef HAL_PWREx_EnableOverDrive(void) { return HAL_OK; }

// ---- DMA, ADC1: its scan into adc_raw[] ---------------------------------------------------------------------------
static uint8_t adc_rank[16], adc_ranks;
static uint16_t *dma_dst;
static uint32_t dma_len;
static const struct { GPIO_TypeDef *port; uint16_t pin; } emitter[4] = {
    {GPIOB, GPIO_PIN_11}, {GPIOB, GPIO_PIN_12}, {GPIOA, GPIO_PIN_0}, {GPIOA, GPIO_PIN_1}};   // FL, L, R, FR
static uint8_t lit[4];          // each emitter as its last scan saw it

HAL_StatusTypeDef HAL_DMA_Init(DMA_HandleTypeDef *hdma) { (void)hdma; return HAL_OK; }
HAL_StatusTypeDef HAL_DMA_DeInit(DMA_HandleTypeDef *hdma) { (void)hdma; return HAL_OK; }
void HAL_DMA_IRQHandler(DMA_HandleTypeDef *hdma) { (void)hdma; }

// a channel's conversion (counts): its phototransistors (ch9 FL, ch8 L, ch15 R, ch14 FR) dark or lit, the
// battery (ch10) through its divider (its firmware: x 3 / 2)
static uint16_t adc_sample(int ch) {
  double v = 0;
  int s = ch == 9 ? 0 : ch == 8 ? 1 : ch == 15 ? 2 : ch == 14 ? 3 : -1;
  if (s >= 0) v = ir_dark[s] + (lit[s] ? ir_signal[s] : 0.0) + ir_noise * gauss();
  else if (ch == 10) v = battery_v * 2.0 / 3.0 / 3.3 * 4096.0;
  return (uint16_t)(v < 0 ? 0 : v > 4095 ? 4095 : lround(v));
}

static void adc_scan(void) {
  for (int k = 0; k < 4; k++) lit[k] = (emitter[k].port->ODR & emitter[k].pin) != 0;
  for (uint32_t k = 0; k < dma_len && dma_dst; k++) dma_dst[k] = adc_sample(adc_rank[k % (adc_ranks ? adc_ranks : 1)]);
}

HAL_StatusTypeDef HAL_ADC_Init(ADC_HandleTypeDef *hadc) {
  HAL_ADC_MspInit(hadc);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_ConfigChannel(ADC_HandleTypeDef *hadc, ADC_ChannelConfTypeDef *c) {
  (void)hadc;
  if (c->Rank >= 1 && c->Rank <= 16) {
    adc_rank[c->Rank - 1] = (uint8_t)c->Channel;
    if (c->Rank > adc_ranks) adc_ranks = (uint8_t)c->Rank;
  }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Start_DMA(ADC_HandleTypeDef *hadc, uint32_t *data, uint32_t length) {
  (void)hadc;
  advance(CALL_NS * 25);
  dma_dst = (uint16_t *)data;               // its stream moves half-words
  dma_len = length;
  irq_at[EV_ADC] = now_ns + ADC_SCAN_NS;
  recheck();
  return HAL_OK;
}
HAL_StatusTypeDef HAL_ADC_Stop_DMA(ADC_HandleTypeDef *hadc) { (void)hadc; return HAL_OK; }
void HAL_ADC_ConvCpltCallback(ADC_HandleTypeDef *hadc) { (void)hadc; }

// ---- SPI: its encoders (SPI2) and its gyro (SPI3) -------------------------------------------------------------------
static struct { uint16_t command, previous, answer, sampled; } as5055[2];
static struct { uint8_t reg[128]; uint8_t addr, read; int bytes; uint64_t sample; int16_t z; } imu;

static double encoder_angle(int i) {
  return encoder[i].angle + encoder[i].rate * (double)(now_ns - encoder[i].t0);
}

// its angle now as its frame carries it: 12 bits in bits 13..2, even parity in bit 0
static uint16_t as5055_angle(int i) {
  double turns = encoder_angle(i) / (2 * M_PI);
  uint16_t word = (uint16_t)(((uint32_t)floor((turns - floor(turns)) * 4096.0) & 0xFFF) << 2), parity = 0;
  for (int b = 1; b < 16; b++) parity ^= (word >> b) & 1;
  return (uint16_t)(word | parity);
}

static void imu_sample(void) {
  uint64_t k = now_ns / GYRO_ODR_NS;
  if (k == imu.sample) return;
  imu.sample = k;
  if (imu.reg[0x06] & 0x40) {               // asleep (PWR_MGMT_1's reset value): its outputs hold
    return;
  }
  double raw = (gyro_dps + gyro_noise_dps * gauss()) * 65.5;
  imu.z = (int16_t)(raw > 32767 ? 32767 : raw < -32768 ? -32768 : lround(raw));
}

static uint8_t imu_byte(uint8_t out) {
  if (imu.bytes++ == 0) {
    imu.addr = out & 0x7F;
    imu.read = out & 0x80;
    return 0xFF;
  }
  uint8_t a = imu.addr++ & 0x7F, r = 0;
  if (!imu.read) {
    imu.reg[a] = out;
  } else if (a == 0x00) {
    r = 0xE1;                               // WHO_AM_I
  } else if (a == 0x37 || a == 0x38) {      // GYRO_ZOUT_H, _L
    imu_sample();
    r = a == 0x37 ? (uint8_t)((uint16_t)imu.z >> 8) : (uint8_t)(imu.z & 0xFF);
  } else {
    r = imu.reg[a];
  }
  return r;
}

#define ENC_PORT GPIOC
static const uint16_t enc_pin[2] = {GPIO_PIN_1, GPIO_PIN_13};      // its CS0 (left), CS1 (right)
#define IMU_PORT GPIOD
#define IMU_PIN GPIO_PIN_2

static void gpio_changed(GPIO_TypeDef *port, uint16_t pins, uint32_t before) {
  uint32_t now = port->ODR;
  for (int k = 0; k < 4; k++)
    if (port == emitter[k].port && (pins & emitter[k].pin) && ((before ^ now) & emitter[k].pin)) {
      irq_at[EV_ADC] = now_ns + ADC_SCAN_NS;        // its next scan's reading of that channel
      recheck();
    }
  if (port == IMU_PORT && (pins & IMU_PIN) && (before & IMU_PIN) && !(now & IMU_PIN)) imu.bytes = 0;
  if (port != ENC_PORT) return;
  for (int k = 0; k < 2; k++) {
    if (!(pins & enc_pin[k])) continue;
    int fell = (before & enc_pin[k]) && !(now & enc_pin[k]), rose = !(before & enc_pin[k]) && (now & enc_pin[k]);
    if (fell) {
      as5055[k].command = 0;
      as5055[k].answer = (as5055[k].previous & 0x7FFF) == 0x7FFF ? as5055[k].sampled : 0;
    } else if (rose) {
      as5055[k].previous = as5055[k].command;
      as5055[k].sampled = as5055_angle(k);
    }
  }
}

static uint16_t spi_word(SPI_HandleTypeDef *h, uint16_t out) {
  if (h->Instance == SPI3) return !(IMU_PORT->ODR & IMU_PIN) ? imu_byte((uint8_t)out) : 0xFF;
  for (int k = 0; k < 2; k++) {
    if (ENC_PORT->ODR & enc_pin[k]) continue;
    as5055[k].command = out;
    return as5055[k].answer;
  }
  return 0xFFFF;
}

static int spi16(SPI_HandleTypeDef *h) { return h->Init.DataSize == SPI_DATASIZE_16BIT; }
static void spi_time(SPI_HandleTypeDef *h, uint16_t n) { advance(SPI_CALL_NS + n * SPI_BIT_NS * (spi16(h) ? 16 : 8)); }

HAL_StatusTypeDef HAL_SPI_Init(SPI_HandleTypeDef *hspi) {
  HAL_SPI_MspInit(hspi);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_TransmitReceive(SPI_HandleTypeDef *h, uint8_t *tx, uint8_t *rx, uint16_t n, uint32_t timeout) {
  (void)timeout;
  spi_time(h, n);
  for (uint16_t i = 0; i < n; i++) {
    if (spi16(h)) ((uint16_t *)rx)[i] = spi_word(h, ((uint16_t *)tx)[i]);
    else rx[i] = (uint8_t)spi_word(h, tx[i]);
  }
  return HAL_OK;
}
HAL_StatusTypeDef HAL_SPI_Transmit(SPI_HandleTypeDef *h, uint8_t *data, uint16_t n, uint32_t timeout) {
  uint8_t sink[64];
  if (spi16(h) || n > sizeof sink / 2) return HAL_ERROR;
  return HAL_SPI_TransmitReceive(h, data, sink, n, timeout);
}
HAL_StatusTypeDef HAL_SPI_Receive(SPI_HandleTypeDef *h, uint8_t *data, uint16_t n, uint32_t timeout) {
  return HAL_SPI_TransmitReceive(h, data, data, n, timeout);   // a master's receive sends what the buffer holds
}

// ---- TIM ----------------------------------------------------------------------------------------------------------------
static void tim_start(int i) {
  TIM_TypeDef *t = &ksim_tim[i];
  if (t->CR1 & TIM_CR1_CEN) return;
  t->CR1 |= TIM_CR1_CEN;
  tim_base_cyc[i] = cyc_now() - (uint64_t)t->CNT * (t->PSC + 1);
}
HAL_StatusTypeDef HAL_TIM_Base_Init(TIM_HandleTypeDef *h) {
  h->Instance->PSC = h->Init.Prescaler;
  h->Instance->ARR = h->Init.Period;
  HAL_TIM_Base_MspInit(h);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Init(TIM_HandleTypeDef *h) {
  h->Instance->PSC = h->Init.Prescaler;
  h->Instance->ARR = h->Init.Period;
  HAL_TIM_PWM_MspInit(h);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_ConfigChannel(TIM_HandleTypeDef *h, TIM_OC_InitTypeDef *c, uint32_t ch) {
  *(&h->Instance->CCR1 + (ch >> 2)) = c->Pulse;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIMEx_MasterConfigSynchronization(TIM_HandleTypeDef *h, TIM_MasterConfigTypeDef *c) {
  (void)h, (void)c;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_ConfigClockSource(TIM_HandleTypeDef *h, TIM_ClockConfigTypeDef *c) {
  (void)h, (void)c;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIMEx_ConfigBreakDeadTime(TIM_HandleTypeDef *h, TIM_BreakDeadTimeConfigTypeDef *c) {
  (void)h, (void)c;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Start(TIM_HandleTypeDef *h, uint32_t ch) {
  advance(CALL_NS * 3);
  h->Instance->CCER |= 1u << ch;
  tim_start(tim_index(h->Instance));
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_PWM_Stop(TIM_HandleTypeDef *h, uint32_t ch) {
  advance(CALL_NS * 3);
  h->Instance->CCER &= ~(1u << ch);
  if (!(h->Instance->CCER & 0x1111u)) h->Instance->CR1 &= ~TIM_CR1_CEN;
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_Base_Start(TIM_HandleTypeDef *h) {
  advance(CALL_NS * 3);
  tim_start(tim_index(h->Instance));
  return HAL_OK;
}
HAL_StatusTypeDef HAL_TIM_Base_Start_IT(TIM_HandleTypeDef *h) {
  int i = tim_index(h->Instance);
  h->Instance->DIER |= TIM_DIER_UIE;
  tim_start(i);
  if (i == 4 || i == 5) tim_schedule(i);
  recheck();
  return HAL_OK;
}
void HAL_TIM_IRQHandler(TIM_HandleTypeDef *h) {
  if (h->Instance->SR & TIM_SR_UIF) {
    h->Instance->SR &= ~TIM_SR_UIF;
    HAL_TIM_PeriodElapsedCallback(h);
  }
}
__attribute__((weak)) void HAL_TIM_PeriodElapsedCallback(TIM_HandleTypeDef *h) { (void)h; }
__attribute__((weak)) void HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *h) { (void)h; }    // its msp has none
void ksim_tim_set_counter(TIM_TypeDef *t, uint32_t cnt) {
  int i = tim_index(t);
  t->CNT = cnt;
  tim_base_cyc[i] = cyc_now() - (uint64_t)cnt * (t->PSC + 1);
  if (i == 4 || i == 5) tim_schedule(i);
  recheck();
}
void ksim_tim_set_autoreload(TIM_HandleTypeDef *h, uint32_t arr) {
  TIM_TypeDef *t = h->Instance;
  int i = tim_index(t);
  tim_sync(i);
  t->ARR = arr;
  h->Init.Period = arr;
  if (t->CNT > arr) t->CNT = 0;
  tim_base_cyc[i] = cyc_now() - (uint64_t)t->CNT * (t->PSC + 1);
  if (i == 4 || i == 5) tim_schedule(i);
  recheck();
}

// ---- USART2 -----------------------------------------------------------------------------------------------------------
static char tx[1 << 20];
static uint32_t tx_len;

static void uart_out(const char *s, size_t n) {
  for (size_t i = 0; i < n; i++)
    if (tx_len < sizeof(tx) && s[i] != '\r') tx[tx_len++] = s[i];
  advance(n * UART_BYTE_NS);
}
HAL_StatusTypeDef HAL_UART_Init(UART_HandleTypeDef *h) {
  HAL_UART_MspInit(h);
  return HAL_OK;
}
HAL_StatusTypeDef HAL_UART_Transmit(UART_HandleTypeDef *h, const uint8_t *data, uint16_t n, uint32_t timeout) {
  (void)h, (void)timeout;
  uart_out((const char *)data, n);
  return HAL_OK;
}
int printf(const char *fmt, ...) {
  char buf[4096];
  va_list ap;
  va_start(ap, fmt);
  int n = vsnprintf(buf, sizeof buf, fmt, ap);
  va_end(ap);
  if (n > 0) uart_out(buf, (size_t)(n < (int)sizeof buf ? n : (int)sizeof buf - 1));
  return n;
}

// ---- Its main() -------------------------------------------------------------------------------------------------------
static void fw_entry(void) {
  in_fw = 1;
  ocelli_main();
  state = OSIM_HALTED;
  for (;;) swapcontext(&fw_ctx, &sim_ctx);
}

// ---- Simulator API ----------------------------------------------------------------------------------------------------
int osim_boot(uint64_t seed) {
  rng ^= seed * 0x2545F4914F6CDD1Dull + 1;
  imu.reg[0x06] = 0x41;                     // PWR_MGMT_1 at reset: asleep
  GPIOB->IDR |= GPIO_PIN_13 | GPIO_PIN_14 | GPIO_PIN_15;
  fw_stack = malloc(STACK_BYTES);
  if (!fw_stack) return 0;
  getcontext(&fw_ctx);
  fw_ctx.uc_stack.ss_sp = fw_stack;
  fw_ctx.uc_stack.ss_size = STACK_BYTES;
  fw_ctx.uc_link = NULL;
  makecontext(&fw_ctx, fw_entry, 0);
  return 1;
}
// Runs its firmware until this time (ns since it was switched on); its state (0 running).
uint8_t osim_run_until(uint64_t t_ns) {
  if (state != OSIM_RUNNING) return state;
  until_ns = t_ns;
  recheck();
  if (now_ns < until_ns) swapcontext(&sim_ctx, &fw_ctx);
  return state;
}
uint64_t osim_time_ns(void) { return now_ns; }
void osim_set_encoder(int side, double angle, double rad_per_ns) {
  if (side >= 0 && side < 2) {
    encoder[side].angle = angle;
    encoder[side].rate = rad_per_ns;
    encoder[side].t0 = now_ns;
  }
}
void osim_set_ir(int i, double counts) {
  if (i >= 0 && i < 4) ir_signal[i] = counts;
}
void osim_set_noise(double ir_counts, double gyro_dps_rms) {
  ir_noise = ir_counts;
  gyro_noise_dps = gyro_dps_rms;
}
void osim_set_gyro(double dps) { gyro_dps = dps; }
void osim_set_battery(double volts) { battery_v = volts; }
void osim_set_switch(int i, int pressed) {
  if (i >= 0 && i < 3) switch_pressed[i] = pressed != 0;
}
// a motor's drive: 1 and its duty (of its battery, + forward) while its channel runs; 0 (brake) when stopped
int osim_motor(int side, double *duty) {
  uint32_t ch = side ? 4 : 2, ccer = TIM1->CCER & (1u << (4 * (ch - 1)));
  if (!(TIM1->CR1 & TIM_CR1_CEN) || !ccer) {
    *duty = 0;
    return 0;
  }
  double d = (double)(side ? TIM1->CCR4 : TIM1->CCR2) / (double)(TIM1->ARR + 1);
  int forward = side ? (GPIOA->ODR & GPIO_PIN_10) != 0 : (GPIOA->ODR & GPIO_PIN_8) == 0;
  *duty = forward ? d : -d;
  return 1;
}
uint32_t osim_leds(void) { return (GPIOC->ODR >> 6) & 0xF; }
uint32_t osim_console(char *buffer, uint32_t size) {
  uint32_t n = tx_len < size ? tx_len : size;
  memcpy(buffer, tx, n);
  memmove(tx, tx + n, tx_len - n);
  tx_len -= n;
  return n;
}
