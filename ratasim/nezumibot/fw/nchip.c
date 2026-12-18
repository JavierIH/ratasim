// NezumiBot's chip (STM32F401) simulated: its main() in a coroutine, its SysTick (clock, encoders, the sensors'
// filter) once per simulated millisecond, and what its code touches through libopencm3 (ratasim/opencm3): the
// motors' PWM (TIM2: OC1 left, OC3 right, as it is wired since its repair: 9d5597b, "motores invertidos") and the
// TB6612's direction and standby pins, the encoders' counters (TIM4 left, TIM3 right), the sensors' ADC1 sequence that
// DMA keeps copying into sensors_raw, USART1, and its start/stop module's line (PB9, a minisumo start module: high
// once started by its remote). Python (nezumibot/robot.py) drives it with the nsim_* functions at the end.
//
// Time (ratasim/chip/core.h): main() yields every CORE_YIELD_CALLS calls of what its waiting loops poll
// (get_clock_ticks, get_sensor_bool) and in delay(); computation takes no simulated time.
#define _GNU_SOURCE
#include <stdbool.h>
#include "fakecm3.h"
#define CORE_YIELD_CALLS 8
#include "core.h"     // ratasim/chip: main() in a coroutine, its millisecond, its serial port's output

extern void sys_tick_handler(void);
extern volatile uint16_t *get_sensors_raw(void);

static uint32_t cycles;

void nsim_poll(void) { core_poll(); }
void nsim_wait_tick(void) {
  if (!core_in_isr) core_yield();
}
uint32_t nsim_cycles(void) { return cycles; }

// main()'s menu polls the sensors' booleans in a loop
bool __real_get_sensor_bool(int index);
bool __wrap_get_sensor_bool(int index) {
  nsim_poll();
  return __real_get_sensor_bool(index);
}

// ---- GPIO: its outputs, and its inputs as the simulator sets them ----
static uint16_t odr[4], idr[4];
void gpio_set(uint32_t port, uint16_t pins) { odr[port & 3] |= pins; }
void gpio_clear(uint32_t port, uint16_t pins) { odr[port & 3] &= (uint16_t)~pins; }
void gpio_toggle(uint32_t port, uint16_t pins) { odr[port & 3] ^= pins; }
uint16_t gpio_get(uint32_t port, uint16_t pins) { return (odr[port & 3] | idr[port & 3]) & pins; }

// ---- Timers: PWM compare values, encoders' counters ----
static uint32_t oc[9][4];
static uint16_t cnt[9];
void timer_set_oc_value(uint32_t tim, enum tim_oc_id id, uint32_t value) {
  if (tim < 9 && (unsigned)id < 4) oc[tim][id] = value;
}
uint32_t timer_get_counter(uint32_t tim) { return tim < 9 ? cnt[tim] : 0; }
void timer_set_counter(uint32_t tim, uint32_t count) {
  if (tim < 9) cnt[tim] = (uint16_t)count;
}
uint32_t dwt_read_cycle_counter(void) {
  nsim_poll();
  return cycles;
}

// ---- USART1 (printf) ----
void usart_send_blocking(uint32_t usart, uint16_t data) {
  (void)usart;
  core_tx_put((char)data);
}
int nsim_printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  int n = core_vprintf(fmt, ap);
  va_end(ap);
  return n;
}
static uint32_t scratch;
volatile uint32_t *zsim_mmio32(uint32_t addr) {
  (void)addr;
  scratch = 0;
  return &scratch;
}

// ---- Simulator API ----
int nsim_boot(void) { return core_boot(); }

uint8_t nsim_step(void) {
  if (core_state != CORE_RUNNING) return core_state;
  core_tick++;
  cycles += 84000u;
  core_isr(sys_tick_handler);
  return core_resume();
}

uint32_t nsim_time_ms(void) { return core_tick; }
void nsim_set_encoders(int32_t left, int32_t right) {   // ticks, forward positive (encoders.c negates the left)
  cnt[4] = (uint16_t)(-left);
  cnt[3] = (uint16_t)right;
}
void nsim_set_sensors(uint16_t fl, uint16_t l, uint16_t r, uint16_t fr) {   // ADC counts, DMA's order (sensors.c)
  volatile uint16_t *raw = get_sensors_raw();
  raw[0] = fl;
  raw[1] = l;
  raw[2] = r;
  raw[3] = fr;
}
static int16_t duty(uint32_t pwm, int fwd, int back) {
  if (fwd == back) return 0;    // both high or both low: brake
  return (int16_t)(fwd ? (int32_t)pwm : -(int32_t)pwm);
}
void nsim_get_motors(int16_t *left, int16_t *right, uint8_t *enabled) {   // duty in 1/1024, forward positive
  *left = duty(oc[2][TIM_OC1], (odr[GPIOA] & GPIO6) != 0, (odr[GPIOA] & GPIO7) != 0);
  *right = duty(oc[2][TIM_OC3], (odr[GPIOB] & GPIO1) != 0, (odr[GPIOB] & GPIO2) != 0);
  *enabled = (odr[GPIOB] & GPIO0) != 0;
}
void nsim_set_start_module(uint8_t started) {   // its start/stop module's output on PB9: high started, low stopped
  if (started)
    idr[GPIOB & 3] |= GPIO9;
  else
    idr[GPIOB & 3] &= (uint16_t)~GPIO9;
}
uint32_t nsim_uart_tx(char *buffer, uint32_t size) { return core_tx_take(buffer, size); }
