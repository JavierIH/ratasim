// An STM32's project of CubeMX's HAL on the starter robot: its chip on ratasim's HAL (../hal.h), its pins wired to the
// robot's motors, encoders and sensors as the project's wiring.h says. The project's own files run unchanged, with the
// types and constants of its Drivers' headers; the HAL_* functions they call are here, and:
//
//   registers   memory of the PC's (cube_periph): its GPIO's (ODR, IDR, BSRR, BRR), its timers' (CNT, CCRx, ARR, PSC,
//               CR1, DIER, CCMRx, CCER), DWT->CYCCNT and SysTick->VAL, kept up to date here; the rest only hold what
//               is written to them
//   timers      count at their clock's pace (its RCC's, as SystemClock_Config sets it); interrupts at their update
//               and compare matches, PWM as their channels are set, encoder mode on the robot's wheels
//   interrupts  by their number, from its device's header (cube.py: vectors.c), enabled and nested by its NVIC's
//               priorities; what completes later (DMA, _IT) calls its callback when it is done
//   ADC, SPI, I2C, UART, EXTI, flash: what wiring.h puts on them
//
// Time: its own clock (now_ns), moved by what its calls take (a SPI transfer its bits, a conversion its microseconds)
// and by each pass of its loops (include/pass.h); the rest of its computation takes none. An interrupt comes in the
// middle of what main() was doing. Each millisecond the robot takes its motors' duty, and gives its sensors.
#include CUBE_HAL_H
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <sys/mman.h>
#include "hal.h"

using std::max;
using std::min;

#define PASS_NS 50                  // a loop's pass, of a few cycles
#define CALL_NS 100                 // a HAL call that only touches registers
#define ISR_NS 200                  // an interrupt's entry and return
#define SYNC_NS 500                 // the longest its timers' counts go without being brought up to date
#define ADC_NS 2000                 // a conversion, with its sampling
#define CALLBACK_PRIORITY 1         // what completes by DMA: as an interrupt of this priority
#define MS 1000000ull
#define NEVER (~0ull)

extern "C" {
// 0x40000000 to 0x5FFFFFFF: of its 512 MB the PC gives only the pages that are touched
unsigned char cube_periph[0x20000000] __attribute__((aligned(4096)));
unsigned char cube_uid[12] = {1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12};
SysTick_Type cube_systick;
SCB_Type cube_scb;
NVIC_Type cube_nvic;
DWT_Type cube_dwt;
CoreDebug_Type cube_coredebug;
ITM_Type cube_itm;
FPU_Type cube_fpu;
uint32_t SystemCoreClock = 16000000;
__IO uint32_t uwTick;
extern int hal_own_clock;               // ../hal_sim.c: its functions do not give back control, this file's clock does
extern double hal_wheel_turns[2];       // its wheels', forward
extern const int cube_irqs;             // vectors.c
extern void (*const cube_vectors[])(void);
extern const char *const cube_names[];
extern const short cube_update_irq[], cube_compare_irq[], cube_pin_irq[], cube_adc_irq[];
int cube_main(void);
void SysTick_Handler(void) __attribute__((weak));
void HAL_IncTick(void);
}

static uint64_t now_ns, check_ns;       // its time; when something is to be looked at (checkpoint)
static uint32_t ms_done;                // whole milliseconds of the robot's run so far
static void advance(uint64_t ns);
static void say(const char *what, const char *which) { hal_printf("ratasim: %s%s\n", what, which); }

// ---- What is on each pin: wiring.h ----------------------------------------------------------------------------------
enum { PORTS = 11 };
static GPIO_TypeDef *const ports[PORTS] = {GPIOA, GPIOB, GPIOC,
#ifdef GPIOD
  GPIOD,
#else
  nullptr,
#endif
#ifdef GPIOE
  GPIOE,
#else
  nullptr,
#endif
#ifdef GPIOF
  GPIOF,
#else
  nullptr,
#endif
#ifdef GPIOG
  GPIOG,
#else
  nullptr,
#endif
#ifdef GPIOH
  GPIOH,
#endif
};
struct Line {                       // a pin (its port * 16 + its number), or a timer's channel
  int pin = -1;
  TIM_TypeDef *tim = nullptr;
  int channel = 0;
  Line() {}
  Line(int p) : pin(p) {}
  Line(TIM_TypeDef *t, int c) : tim(t), channel(c) {}
  bool there() const { return pin >= 0 || tim; }
};
enum Kind { SHARP, REFLECTIVE, BATTERY, GYRO, DIGITAL_IR, BUTTON };
struct Device {                     // on an ADC's channel, or on a pin
  Kind kind;
  ADC_TypeDef *adc;
  int channel, sensor;              // the channel, or the pin
  Line emitter;
  float a, b;
  int every_ms, mm;                 // a Sharp's: how often it measures, its last measure
};
enum Chip { MPU, LSM, ICM42, AS5047, MA730 };
struct Slave {                      // on a SPI, its chip select, or on an I2C
  Chip chip;
  const void *bus;
  int cs, side;                     // -1: selected by hardware, or none; an encoder's wheel
  double counts;                    // an encoder's turns for one of its wheel
  uint8_t id;
  uint8_t regs[128];
  int n;                            // bytes since it was selected
  uint8_t at;
  bool read;
  uint16_t command, answer;
};
static struct { Line in1, in2, pwm; int dir, forward; } motors[2] = {{{}, {}, {}, -1, 1}, {{}, {}, {}, -1, 1}};
static struct { TIM_TypeDef *tim; int a, b; double counts; int64_t given; } wheels[2] = {{nullptr, -1, -1, 0, 0},
                                                                                         {nullptr, -1, -1, 0, 0}};
static Device devices[24];
static Slave slaves[8];
static int device_count, slave_count, standby_pin = -1, led_pin = -1, led_on = 1;
static Line fan_line;
static double clock_mhz;
static int ir_mm[HAL_IR_COUNT], button_down;
static float gyro_dps, battery_v;

static Device &device(Kind kind, ADC_TypeDef *adc, int channel, int sensor, float a, float b = 0) {
  Device &d = devices[min(device_count++, 23)];
  return d = Device{kind, adc, channel, sensor, Line(), a, b, 0, HAL_IR_FAR_MM};
}
static Slave &slave(Chip chip, const void *bus, int cs, uint8_t id) {
  Slave &s = slaves[min(slave_count++, 7)];
  s = Slave();
  return s.chip = chip, s.bus = bus, s.cs = cs, s.id = id, s;
}
namespace wire {        // wiring.h's words
enum { LEFT = HAL_LEFT, RIGHT = HAL_RIGHT, FL = HAL_FL, SL = HAL_SL, SR = HAL_SR, FR = HAL_FR };
enum { LOW = 0, HIGH = 1, NO_CS = -1 };
#define PORT_PINS(P, n) \
  P##0 = 16 * n, P##1, P##2, P##3, P##4, P##5, P##6, P##7, P##8, P##9, P##10, P##11, P##12, P##13, P##14, P##15
enum { PORT_PINS(PA, 0), PORT_PINS(PB, 1), PORT_PINS(PC, 2), PORT_PINS(PD, 3), PORT_PINS(PE, 4), PORT_PINS(PF, 5),
       PORT_PINS(PG, 6), PORT_PINS(PH, 7) };
struct Sharp { float k, c; int ms; };       // volts = k / (cm + c), a measure every ms: near their datasheets' curves
static const Sharp GP2Y0A51 = {6.46f, 1.15f, 17}, GP2Y0A41 = {12.0f, 0.44f, 17}, GP2Y0A21 = {33.7f, 4.74f, 38};
static Line pwm(TIM_TypeDef *tim, int channel) { return Line(tim, channel); }
static void clock(double mhz) { clock_mhz = mhz; }
static void motor(int side, Line in1, Line in2) { motors[side] = {in1, in2, Line(), -1, 1}; }
static void motor(int side, Line pwm, Line in1, Line in2) { motors[side] = {in1, in2, pwm, -1, 1}; }
static void motor_dir(int side, Line pwm, int dir, int forward = HIGH) {
  motors[side] = {Line(), Line(), pwm, dir, forward};
}
static void standby(int pin) { standby_pin = pin; }
static void encoder(int side, TIM_TypeDef *tim, double counts) { wheels[side] = {tim, -1, -1, counts, 0}; }
static void encoder(int side, int a, int b, double counts) { wheels[side] = {nullptr, a, b, counts, 0}; }
static void as5047(int side, SPI_TypeDef *spi, int cs, double turns = 1) {
  Slave &s = slave(AS5047, spi, cs, 0);
  s.side = side, s.counts = turns;
}
static void ma730(int side, SPI_TypeDef *spi, int cs, double turns = 1) {
  as5047(side, spi, cs, turns);
  slaves[slave_count - 1].chip = MA730;
}
static void sharp(int sensor, ADC_TypeDef *adc, int channel, Sharp s = GP2Y0A51) {
  device(SHARP, adc, channel, sensor, s.k, s.c).every_ms = s.ms;
}
static void reflective(int sensor, ADC_TypeDef *adc, int channel, Line emitter = Line(), float counts_at_100_mm = 800) {
  device(REFLECTIVE, adc, channel, sensor, counts_at_100_mm).emitter = emitter;
}
static void digital_ir(int sensor, int pin, float mm) { device(DIGITAL_IR, nullptr, pin, sensor, mm); }
static void button(int pin, int pressed = LOW) { device(BUTTON, nullptr, pin, 0, (float)pressed); }
static void battery(ADC_TypeDef *adc, int channel, float ratio) { device(BATTERY, adc, channel, 0, ratio); }
static void analog_gyro(ADC_TypeDef *adc, int channel, float volts_still, float mv_per_dps) {
  device(GYRO, adc, channel, 0, volts_still, mv_per_dps);
}
static void led(int pin, int on = HIGH) { led_pin = pin, led_on = on; }
static void fan(Line line) { fan_line = line; }
#ifdef HAL_SPI_MODULE_ENABLED
static void mpu6500(SPI_TypeDef *spi, int cs) { slave(MPU, spi, cs, 0x70); }
static void mpu9250(SPI_TypeDef *spi, int cs) { slave(MPU, spi, cs, 0x71); }
static void icm20602(SPI_TypeDef *spi, int cs) { slave(MPU, spi, cs, 0x12); }
static void icm20689(SPI_TypeDef *spi, int cs) { slave(MPU, spi, cs, 0x98); }
static void icm42688(SPI_TypeDef *spi, int cs) { slave(ICM42, spi, cs, 0x47); }
static void lsm6dsr(SPI_TypeDef *spi, int cs) { slave(LSM, spi, cs, 0x6B); }
static void lsm6dso(SPI_TypeDef *spi, int cs) { slave(LSM, spi, cs, 0x6C); }
static void lsm6dsl(SPI_TypeDef *spi, int cs) { slave(LSM, spi, cs, 0x6A); }
#endif
#ifdef HAL_I2C_MODULE_ENABLED
static void mpu6050(I2C_TypeDef *i2c) { slave(MPU, i2c, -1, 0x68); }
static void mpu6500(I2C_TypeDef *i2c) { slave(MPU, i2c, -1, 0x70); }
static void icm42688(I2C_TypeDef *i2c) { slave(ICM42, i2c, -1, 0x47); }
static void lsm6dso(I2C_TypeDef *i2c) { slave(LSM, i2c, -1, 0x6C); }
#endif
#pragma GCC diagnostic ignored "-Wunused-function"
static void all(void) {
#include WIRING_H
}
}  // namespace wire

// ---- Pins -----------------------------------------------------------------------------------------------------------
static uint32_t odr_seen[PORTS], output[PORTS], pulled_up[PORTS], exti_pending;
static bool pins_changed = true;       // IDR is to be made again
static struct { int port; bool rise, fall; } exti[16];
static bool irq_pending[256], irq_enabled[256], any_pending;
static uint8_t irq_priority[256];

static void pend(int irq) {
  if (irq >= 0 && irq < 256) irq_pending[irq] = any_pending = true;
}
static bool out(int pin) { return pin >= 0 && ports[pin / 16] && (ports[pin / 16]->ODR >> (pin % 16) & 1); }
static void edge(int pin, bool level) {             // a pin's level is now this one
  const int k = pin % 16;
  if (exti[k].port != pin / 16 || !(level ? exti[k].rise : exti[k].fall)) return;
  exti_pending |= 1u << k;
#ifdef EXTI_PR_PR0
  EXTI->PR |= 1u << k;
#endif
  pend(cube_pin_irq[k]);
}
static void outputs(void) {         // what was written to its ports
  for (int p = 0; p < PORTS; p++) {
    GPIO_TypeDef *g = ports[p];
    if (!g) continue;
    if (g->BSRR_[0]) {
      const uint32_t v = g->BSRR_[0];
      g->BSRR_[0] = 0;
      g->ODR = (g->ODR & ~(v >> 16)) | (v & 0xFFFF);
    }
#ifdef CUBE_GPIO_BRR
    if (g->BRR_[0]) g->ODR &= ~g->BRR_[0], g->BRR_[0] = 0;
#endif
    const uint32_t changed = g->ODR ^ odr_seen[p];
    if (!changed) continue;
    odr_seen[p] = g->ODR, pins_changed = true;
    for (int i = 0; i < slave_count; i++)
      if (slaves[i].cs >= 0 && slaves[i].cs / 16 == p && (changed >> (slaves[i].cs % 16) & 1)) slaves[i].n = 0;
  }
}
extern "C" int cube_bsrr(void) {
  outputs();
  return 0;
}

// ---- Timers ---------------------------------------------------------------------------------------------------------
struct Timer {
  TIM_TypeDef *r;
  int number;
  bool running;
  uint32_t shown, psc, arr;         // its count as it was last put there; what it counts by
  uint64_t done;                    // its matches up to here are told
  double zero, tick;                // when its count was last 0, a count's length (ns)
  uint32_t dier, ccr[4];            // as they were when these two were worked out:
  double due;                       // when it next matches or turns over
  uint64_t next;                    // when it next interrupts
};
#define T(n) {TIM##n, n, false, 0, 0, 0, 0, 0, 0, 0, {}, 0, 0},
static Timer timers[] = {
#ifdef TIM1
  T(1)
#endif
#ifdef TIM2
  T(2)
#endif
#ifdef TIM3
  T(3)
#endif
#ifdef TIM4
  T(4)
#endif
#ifdef TIM5
  T(5)
#endif
#ifdef TIM6
  T(6)
#endif
#ifdef TIM7
  T(7)
#endif
#ifdef TIM8
  T(8)
#endif
#ifdef TIM9
  T(9)
#endif
#ifdef TIM10
  T(10)
#endif
#ifdef TIM11
  T(11)
#endif
#ifdef TIM12
  T(12)
#endif
#ifdef TIM13
  T(13)
#endif
#ifdef TIM14
  T(14)
#endif
#ifdef TIM15
  T(15)
#endif
#ifdef TIM16
  T(16)
#endif
#ifdef TIM17
  T(17)
#endif
#ifdef TIM20
  T(20)
#endif
};
#undef T
static uint32_t apb_hz[2] = {16000000, 16000000}, apb_timer_hz[2] = {16000000, 16000000};     // APB1's, APB2's
#ifndef APB2PERIPH_BASE               // only one (F0, G0)
#define APB2PERIPH_BASE (~(uintptr_t)0)
#endif
static int apb_of(const void *peripheral) { return (uintptr_t)peripheral >= APB2PERIPH_BASE; }

static bool centred(const TIM_TypeDef *r) { return r->CR1 & TIM_CR1_CMS; }
static uint32_t period(const Timer &t) { return centred(t.r) ? max(2 * t.arr, 1u) : t.arr + 1; }
static volatile uint32_t &compare(TIM_TypeDef *r, int channel) { return (&r->CCR1)[channel - 1]; }
static double turns(int side);

static void adc_trigger(int timer);
static bool triggers_adc(int timer);

static double match_ns(const Timer &t, int k) {     // when its count is at channel k's, in this turn of it (up)
  return t.zero + (compare(t.r, k + 1) + 1.0) * t.tick;
}
static uint64_t timer_next(const Timer &t) {
  double next = 1e18;
  if ((t.r->DIER & TIM_DIER_UIE) || triggers_adc(t.number)) next = t.zero + period(t) * t.tick;
  for (int k = 0; k < 4; k++)
    if ((t.r->DIER >> (k + 1) & 1) && compare(t.r, k + 1) <= t.arr) {
      const double at = match_ns(t, k);
      next = min(next, at > (double)t.done ? at : at + period(t) * t.tick);
    }
  return next >= 1e18 ? NEVER : (uint64_t)ceil(next);
}
static void show(Timer &t, double now) {            // its count, now
  uint32_t n = (uint32_t)((now - t.zero) / t.tick + 1e-6);
  if (centred(t.r) && n > t.arr) n = 2 * t.arr - min(n, 2 * t.arr);
  t.r->CNT = t.shown = n;
}
static bool as_it_was(const Timer &t) {             // nobody wrote to it since it was last looked at
  const TIM_TypeDef *r = t.r;
  return r->CNT == t.shown && r->PSC == t.psc && r->ARR == t.arr && r->DIER == t.dier && !r->EGR &&
         r->CCR1 == t.ccr[0] && r->CCR2 == t.ccr[1] && r->CCR3 == t.ccr[2] && r->CCR4 == t.ccr[3];
}
static void timer_look(Timer &t) {
  TIM_TypeDef *r = t.r;
  if (!(r->CR1 & TIM_CR1_CEN)) {
    t.running = false;
    return;
  }
  const int side = r == wheels[0].tim ? 0 : r == wheels[1].tim ? 1 : -1;
  if (side >= 0 && (r->SMCR & 7)) {
    const int64_t at = (int64_t)floor(turns(side) * wheels[side].counts);
    if (t.running && at != wheels[side].given) {
      const int64_t n = (int64_t)r->ARR + 1, moved = at - wheels[side].given;
      r->CNT = (uint32_t)((((int64_t)r->CNT + moved) % n + n) % n);
      if (moved < 0) r->CR1 |= TIM_CR1_DIR;
      else r->CR1 &= ~TIM_CR1_DIR;
    }
    wheels[side].given = at;
    t.running = true, t.next = NEVER;
    return;
  }
  const double now = (double)now_ns;
  if (t.running && now < t.due && as_it_was(t)) return show(t, now);
  if (r->EGR & TIM_EGR_UG) r->CNT = 0, r->EGR = 0, t.running = false;
  if (!t.running || r->CNT != t.shown || r->PSC != t.psc || r->ARR != t.arr) {      // started, or written to
    t.psc = r->PSC, t.arr = r->ARR;
    t.tick = (t.psc + 1) * 1e9 / apb_timer_hz[apb_of(r)];
    t.zero = now - r->CNT * t.tick;
    if (!t.running) t.done = now_ns;
    t.running = true;
  }
  const double turn = period(t) * t.tick;
  for (int k = 0; k < 4; k++) {
    const double at = match_ns(t, k);
    if (at > (double)t.done && at <= now) {
      r->SR |= TIM_SR_CC1IF << k;
      if (r->DIER >> (k + 1) & 1) pend(cube_compare_irq[t.number]);
    }
  }
  t.done = now_ns;
  if (now >= t.zero + turn) {
    t.zero += floor((now - t.zero) / turn) * turn;
    r->SR |= TIM_SR_UIF;
    if (r->DIER & TIM_DIER_UIE) pend(cube_update_irq[t.number]);
    adc_trigger(t.number);
    if (r->CR1 & TIM_CR1_OPM) {
      r->CR1 &= ~TIM_CR1_CEN;
      r->CNT = 0, t.running = false;
      return;
    }
  }
  show(t, now);
  t.dier = r->DIER, t.due = t.zero + turn, t.next = timer_next(t);
  for (int k = 0; k < 4; k++) {
    t.ccr[k] = compare(r, k + 1);
    if (match_ns(t, k) > now) t.due = min(t.due, match_ns(t, k));
  }
}
// A channel's PWM, 0 to 1, as its registers have it.
static float duty(TIM_TypeDef *r, int channel) {
  const uint32_t bits = r->CCER >> (4 * (channel - 1));
  if (channel < 1 || channel > 4 || !(bits & 5) || !(r->CR1 & TIM_CR1_CEN)) return 0;       // CCxE, CCxNE
#ifdef TIM_BDTR_MOE
  if (IS_TIM_BREAK_INSTANCE(r) && !(r->BDTR & TIM_BDTR_MOE)) return 0;
#endif
  const uint32_t mode = (channel > 2 ? r->CCMR2 : r->CCMR1) >> (channel & 1 ? 4 : 12) & 7;
  const float top = centred(r) ? (float)max((uint32_t)r->ARR, 1u) : (float)r->ARR + 1;
  float u = min((float)compare(r, channel) / top, 1.0f);
  if (mode == 7) u = 1 - u;
  else if (mode != 6) u = mode == 5;                // forced high, or not PWM
  return bits & 2 ? 1 - u : u;                      // CCxP: low when active
}
static float driven(const Line &l) { return l.tim ? duty(l.tim, l.channel) : (float)out(l.pin); }

// ---- The robot, each millisecond ------------------------------------------------------------------------------------
static struct { double from, to; } spin[2];         // its wheels' turns over the millisecond after they were read
static double turns(int side) {
  const double k = (double)(now_ns - ms_done * MS) / MS;
  return spin[side].from + (spin[side].to - spin[side].from) * min(k, 1.0);
}
static void drive(void) {
  float u[2];
  for (int s = 0; s < 2; s++) {
    const auto &m = motors[s];
    if (m.dir >= 0) u[s] = driven(m.pwm) * (out(m.dir) == (m.forward != 0) ? 1 : -1);
    else u[s] = (driven(m.in1) - driven(m.in2)) * (m.pwm.there() ? driven(m.pwm) : 1);
    if (standby_pin >= 0 && !out(standby_pin)) u[s] = 0;
  }
  hal_motors((int)lroundf(u[0] * HAL_DUTY_MAX), (int)lroundf(u[1] * HAL_DUTY_MAX));
  if (led_pin >= 0) hal_led(out(led_pin) == (led_on != 0));
  if (fan_line.there()) hal_fan((int)(driven(fan_line) * HAL_DUTY_MAX));
}
static int phase(int side) { return (int)((int64_t)floor(turns(side) * wheels[side].counts) & 3); }
static bool encoder_level(int side, int channel) {      // forward, A leads B
  const int i = phase(side);
  return channel ? i == 2 || i == 3 : i == 1 || i == 2;
}
static void inputs(void) {          // its ports' IDR
  pins_changed = false;
  uint32_t v[PORTS];
  for (int p = 0; p < PORTS; p++) v[p] = ports[p] ? (ports[p]->ODR & output[p]) | (pulled_up[p] & ~output[p]) : 0;
  auto put = [&](int pin, bool level) {
    if (pin < 0) return;
    v[pin / 16] = (v[pin / 16] & ~(1u << (pin % 16))) | (uint32_t)level << (pin % 16);
  };
  for (int i = 0; i < device_count; i++) {
    const Device &d = devices[i];
    if (d.kind == BUTTON) put(d.channel, button_down == (int)d.a);
    if (d.kind == DIGITAL_IR) put(d.channel, (float)ir_mm[d.sensor] > d.a);     // low: a wall
  }
  for (int s = 0; s < 2; s++) put(wheels[s].a, encoder_level(s, 0)), put(wheels[s].b, encoder_level(s, 1));
  for (int p = 0; p < PORTS; p++) {
    if (!ports[p] || ports[p]->IDR == v[p]) continue;
    const uint32_t changed = ports[p]->IDR ^ v[p];
    const_cast<volatile uint32_t &>(ports[p]->IDR) = v[p];
    for (int k = 0; k < 16; k++)
      if (changed >> k & 1) edge(16 * p + k, v[p] >> k & 1);
  }
}
static uint64_t edge_next(void) {   // the next edge of an encoder on two pins
  uint64_t next = NEVER;
  for (int s = 0; s < 2; s++) {
    const double speed = (spin[s].to - spin[s].from) * wheels[s].counts;            // counts in this millisecond
    if (wheels[s].a < 0 || fabs(speed) < 1e-9) continue;
    const double at = turns(s) * wheels[s].counts, to = speed > 0 ? floor(at) + 1 : ceil(at) - 1;
    next = min(next, now_ns + (uint64_t)ceil((to - at) / speed * MS) + 1);
  }
  return next;
}
static char rx[1024];
static uint32_t rx_head, rx_len;
static void uart_look(void);
static void new_ms(void) {
  drive();
  hal_delay_ms(1);
  ms_done++;
  for (int i = 0; i < HAL_IR_COUNT; i++) ir_mm[i] = hal_ir_mm(i);
  for (int i = 0; i < device_count; i++) {
    Device &d = devices[i];
    if (d.kind == SHARP && ms_done % (uint32_t)d.every_ms == 0) d.mm = ir_mm[d.sensor];
  }
  gyro_dps = hal_gyro_dps(), battery_v = (float)hal_battery_mv() / 1000;
  button_down = hal_button(), pins_changed = true;
  for (int s = 0; s < 2; s++) spin[s] = {spin[s].to, hal_wheel_turns[s]};
  for (int c; rx_len < sizeof rx && (c = hal_getchar()) >= 0; rx_len++) rx[(rx_head + rx_len) % sizeof rx] = (char)c;
  uart_look();
}

// ---- Its clock, its interrupts --------------------------------------------------------------------------------------
static bool masked, tick_pending;
static uint64_t timers_next;            // when the first of its timers interrupts
static int running = 256, tick_priority = 15;       // the priority of what runs: 256, main()
static uint64_t tick_ns = MS, tick_at = NEVER;      // SysTick's
static struct Later { uint64_t at; void (*f)(void *); void *with; } later[12];     // what is under way: DMA, _IT
static uint64_t adc_next(void);
static void adc_look(void);

static void when(uint64_t ns, void (*f)(void *), void *with) {
  for (Later &l : later)
    if (!l.f) {
      l = {now_ns + ns, f, with};
      check_ns = min(check_ns, l.at);
      return;
    }
}
static void look(void) {            // all that its time has changed
  outputs();
  if ((ms_done + 1) * MS <= now_ns) new_ms();
  if (pins_changed || wheels[0].a >= 0 || wheels[1].a >= 0) inputs();
  timers_next = NEVER;
  for (Timer &t : timers) {
    if (!t.running && !(t.r->CR1 & TIM_CR1_CEN)) continue;
    timer_look(t);
    if (t.running) timers_next = min(timers_next, t.next);
  }
  adc_look();
  static uint64_t cycles_at;
  if (cube_dwt.CTRL & 1) cube_dwt.CYCCNT += (uint32_t)((now_ns - cycles_at) * (SystemCoreClock / 1000000) / 1000);
  cycles_at = now_ns - (now_ns - cycles_at) * (SystemCoreClock / 1000000) % 1000 / (SystemCoreClock / 1000000);
  if (tick_at != NEVER) {
    while (tick_at <= now_ns) tick_at += tick_ns, tick_pending = true, cube_systick.CTRL |= SysTick_CTRL_COUNTFLAG_Msk;
    cube_systick.VAL = (uint32_t)((double)(tick_at - now_ns) / (double)tick_ns * (cube_systick.LOAD + 1));
  }
}
static void run(void (*f)(void), int priority) {
  const int was = running;
  running = priority;
  now_ns += ISR_NS;
  f();
  running = was;
}
static void service(void) {
  while (!masked) {
    int best = -1, priority = running;
    if (tick_pending && tick_priority < priority) best = 1000, priority = tick_priority;
    bool pending = false;
    for (int i = 0; any_pending && i < cube_irqs; i++) {
      pending |= irq_pending[i];
      if (irq_pending[i] && irq_enabled[i] && irq_priority[i] < priority) best = i, priority = irq_priority[i];
    }
    any_pending = pending;
    Later *done = nullptr;
    if (CALLBACK_PRIORITY < priority || (best < 0 && running > CALLBACK_PRIORITY))
      for (Later &l : later)
        if (l.f && l.at <= now_ns && (!done || l.at < done->at)) done = &l;
    if (done) {
      const Later l = *done;
      done->f = nullptr;
      const int was = running;
      running = CALLBACK_PRIORITY;
      now_ns += ISR_NS;
      l.f(l.with);
      running = was;
    } else if (best == 1000) {
      tick_pending = false;
      run(SysTick_Handler ? SysTick_Handler : HAL_IncTick, tick_priority);
    } else if (best >= 0) {
      irq_pending[best] = false;
      if (cube_vectors[best]) {
        run(cube_vectors[best], irq_priority[best]);
      } else {
        irq_enabled[best] = false;
        say("an interrupt it enables has no handler (on its chip it would stay there for good): ",
            cube_names[best] ? cube_names[best] : "?");
      }
    } else {
      return;
    }
  }
}
static uint64_t next_event(void) {
  uint64_t t = min((uint64_t)((ms_done + 1) * MS), min(tick_at, timers_next));
  for (const Later &l : later)
    if (l.f) t = min(t, l.at);
  return min(t, min(edge_next(), adc_next()));
}
static void checkpoint(void) {
  look();
  service();
  check_ns = min(now_ns + SYNC_NS, max(next_event(), now_ns + 1));
}
static void advance(uint64_t ns) {
  const uint64_t end = now_ns + ns;
  do {
    now_ns = max(now_ns, min(end, check_ns));
    if (now_ns >= check_ns) checkpoint();
  } while (now_ns < end);
  checkpoint();
}
static void call(void) { advance(CALL_NS); }        // a HAL call: what its registers have is looked at too

extern "C" {
void cube_pass(void) {
  now_ns += PASS_NS;
  if (now_ns >= check_ns) checkpoint();
}
void cube_nop(void) { now_ns += 6; }
void cube_wait(void) {
  checkpoint();
  const uint64_t next = next_event();
  if (next > now_ns) advance(next - now_ns);
}
void cube_mask(int m) {
  masked = m != 0;
  if (!masked) checkpoint();
}
int cube_masked(void) { return masked; }
int cube_in_isr(void) { return running == 256 ? 0 : 16; }
static int irq_index(int irq) { return irq >= 0 && irq < 256 ? irq : 255; }
void cube_irq_enable(int irq, int on) {
  irq_enabled[irq_index(irq)] = on != 0;
  if (on) check_ns = now_ns;
}
int cube_irq_enabled(int irq) { return irq_enabled[irq_index(irq)]; }
void cube_irq_pend(int irq, int on) {
  irq_pending[irq_index(irq)] = on != 0, any_pending = true;
  check_ns = now_ns;
}
int cube_irq_pending(int irq) { return irq_pending[irq_index(irq)]; }
void cube_irq_priority(int irq, uint32_t priority) {
  if (irq == SysTick_IRQn) tick_priority = (int)priority;
  else irq_priority[irq_index(irq)] = (uint8_t)priority;
}
uint32_t cube_irq_priority_of(int irq) {
  return irq == SysTick_IRQn ? (uint32_t)tick_priority : irq_priority[irq_index(irq)];
}
uint32_t cube_systick_config(uint32_t ticks) {
  cube_systick.LOAD = ticks - 1, cube_systick.CTRL = 7;
  tick_ns = max((uint64_t)((double)ticks * 1e9 / SystemCoreClock + 0.5), (uint64_t)1000);
  tick_at = now_ns + tick_ns, check_ns = now_ns;
  return 0;
}
int cube_print(int c) { return putchar(c); }
void cube_reset(void) {
  say("it resets itself: its run ends here", "");
  for (;;) advance(MS);
}

int main(void) {
  hal_own_clock = 1;
  for (auto &e : exti) e.port = -1;
  for (auto &w : wheels) w = {nullptr, -1, -1, 0, 0};
  wire::all();
  void *const flash = mmap((void *)0x08000000, 0x200000, PROT_READ | PROT_WRITE,        // where its firmware reads it
                           MAP_PRIVATE | MAP_ANONYMOUS | MAP_FIXED_NOREPLACE, -1, 0);
  if (flash == (void *)0x08000000) memset(flash, 0xFF, 0x200000);
  new_ms();
  now_ns = ms_done * MS;
  for (int s = 0; s < 2; s++) spin[s].from = spin[s].to;
  inputs();
  exti_pending = 0;
  cube_main();
  for (;;) advance(MS);
}
}

// ---- The HAL: its core's and its clock's ----------------------------------------------------------------------------
// Its functions by their names in the library, whatever their prototypes in its version (some have a const more).
#define HAL(name) __asm__("HAL_" #name)
typedef HAL_StatusTypeDef Status;

decltype(uwTickFreq) uwTickFreq = HAL_TICK_FREQ_1KHZ;
uint32_t uwTickPrio = 15;
__weak void HAL_IncTick(void) { uwTick += (uint32_t)uwTickFreq; }

Status init_tick(uint32_t priority) HAL(InitTick) __attribute__((weak));
Status init_tick(uint32_t priority) {
  tick_priority = (int)priority, uwTickPrio = priority;
  cube_systick_config(SystemCoreClock / 1000);
  return HAL_OK;
}
extern "C" void HAL_MspInit(void);
Status hal_init(void) HAL(Init);
Status hal_init(void) {
  init_tick(15);
  HAL_MspInit();
  return HAL_OK;
}
uint32_t get_tick(void) HAL(GetTick) __attribute__((weak));
uint32_t get_tick(void) {
  call();
  return uwTick;
}
void delay(uint32_t ms) HAL(Delay) __attribute__((weak));
void delay(uint32_t ms) {
  const uint32_t start = HAL_GetTick(), wait = ms < HAL_MAX_DELAY ? ms + (uint32_t)uwTickFreq : ms;
  while (HAL_GetTick() - start < wait) cube_wait();
}
void suspend_tick(void) HAL(SuspendTick);
void suspend_tick(void) { tick_at = NEVER; }
void resume_tick(void) HAL(ResumeTick);
void resume_tick(void) { tick_at = now_ns + tick_ns; }
uint32_t systick_config(uint32_t ticks) HAL(SYSTICK_Config);
uint32_t systick_config(uint32_t ticks) { return cube_systick_config(ticks); }
void nvic_priority(int irq, uint32_t priority, uint32_t sub) HAL(NVIC_SetPriority);
void nvic_priority(int irq, uint32_t priority, uint32_t sub) { (void)sub, cube_irq_priority(irq, priority); }
void nvic_enable(int irq) HAL(NVIC_EnableIRQ);
void nvic_enable(int irq) { cube_irq_enable(irq, 1); }
void nvic_disable(int irq) HAL(NVIC_DisableIRQ);
void nvic_disable(int irq) { cube_irq_enable(irq, 0); }
void nvic_pend(int irq) HAL(NVIC_SetPendingIRQ);
void nvic_pend(int irq) { cube_irq_pend(irq, 1); }
void nvic_clear(int irq) HAL(NVIC_ClearPendingIRQ);
void nvic_clear(int irq) { cube_irq_pend(irq, 0); }
void nvic_reset(void) HAL(NVIC_SystemReset);
void nvic_reset(void) { cube_reset(); }

// SYSCLK's frequency as its PLL's numbers make it; wiring.h's clock(MHZ) goes first.
static double pll_hz, sysclk_hz = HSI_VALUE;
Status osc_config(RCC_OscInitTypeDef *o) HAL(RCC_OscConfig);
Status osc_config(RCC_OscInitTypeDef *o) {
  if (o->PLL.PLLState != RCC_PLL_ON) return HAL_OK;
#ifdef RCC_PLLSOURCE_HSE
  const bool hse = o->PLL.PLLSource == RCC_PLLSOURCE_HSE;
#else
  const bool hse = false;
#endif
  double in = hse ? HSE_VALUE : HSI_VALUE;
#if defined(CUBE_STM32F1)
  in /= hse ? (o->HSEPredivValue == RCC_HSE_PREDIV_DIV1 ? 1 : 2) : 2;
  pll_hz = in * ((o->PLL.PLLMUL >> 18) + 2);
#elif defined(CUBE_STM32F0) || defined(CUBE_STM32F3)
  if (!hse) in /= 2;
  pll_hz = in * ((o->PLL.PLLMUL >> 18) + 2);
#elif defined(CUBE_STM32G4) || defined(CUBE_STM32L4) || defined(CUBE_STM32G0)
#ifdef RCC_PLLSOURCE_MSI
  if (o->PLL.PLLSource == RCC_PLLSOURCE_MSI) in = MSI_VALUE;
#endif
  const uint32_t m = o->PLL.PLLM;
  pll_hz = in / (m >= 16 ? (m >> 4) + 1 : max(m, 1u)) * o->PLL.PLLN;
#ifdef CUBE_STM32G0
  pll_hz /= (o->PLL.PLLR >> 29) + 1;
#else
  pll_hz /= o->PLL.PLLR;
#endif
#else
  pll_hz = in / o->PLL.PLLM * o->PLL.PLLN / o->PLL.PLLP;            // F4, F7, H7
#endif
  return HAL_OK;
}
static uint32_t divider(uint32_t value) {           // its buses' dividers, RCC_HCLK_DIV2 ...
#ifdef RCC_HCLK_DIV2
  if (value == RCC_HCLK_DIV2) return 2;
  if (value == RCC_HCLK_DIV4) return 4;
  if (value == RCC_HCLK_DIV8) return 8;
  if (value == RCC_HCLK_DIV16) return 16;
#endif
#ifdef RCC_APB1_DIV2
  if (value == RCC_APB1_DIV2 || value == RCC_APB2_DIV2) return 2;
  if (value == RCC_APB1_DIV4 || value == RCC_APB2_DIV4) return 4;
#endif
  return 1;
}
Status clock_config(RCC_ClkInitTypeDef *c, uint32_t latency) HAL(RCC_ClockConfig);
Status clock_config(RCC_ClkInitTypeDef *c, uint32_t latency) {
  (void)latency;
  sysclk_hz = c->SYSCLKSource == RCC_SYSCLKSOURCE_PLLCLK ? pll_hz :
              c->SYSCLKSource == RCC_SYSCLKSOURCE_HSE ? (double)HSE_VALUE : (double)HSI_VALUE;
  if (clock_mhz > 0) sysclk_hz = clock_mhz * 1e6;
  double hclk = sysclk_hz;
  const uint32_t ahb = c->AHBCLKDivider;
  if (ahb == RCC_SYSCLK_DIV2) hclk /= 2;
  if (ahb == RCC_SYSCLK_DIV4) hclk /= 4;
  if (ahb == RCC_SYSCLK_DIV8) hclk /= 8;
#if defined(CUBE_STM32H7)
  hclk = ahb == RCC_HCLK_DIV2 ? sysclk_hz / 2 : ahb == RCC_HCLK_DIV4 ? sysclk_hz / 4 : sysclk_hz;
  const uint32_t div[2] = {c->APB1CLKDivider == RCC_APB1_DIV2 ? 2u : c->APB1CLKDivider == RCC_APB1_DIV4 ? 4u : 1u,
                           c->APB2CLKDivider == RCC_APB2_DIV2 ? 2u : c->APB2CLKDivider == RCC_APB2_DIV4 ? 4u : 1u};
#elif defined(RCC_CFGR_PPRE2) || defined(RCC_CFGR_PPRE2_DIV2)
  const uint32_t div[2] = {divider(c->APB1CLKDivider), divider(c->APB2CLKDivider)};
#else
  const uint32_t div[2] = {divider(c->APB1CLKDivider), divider(c->APB1CLKDivider)};
#endif
  SystemCoreClock = (uint32_t)(hclk + 0.5);
  for (int i = 0; i < 2; i++) {
    apb_hz[i] = SystemCoreClock / div[i];
    apb_timer_hz[i] = div[i] > 1 ? 2 * apb_hz[i] : apb_hz[i];
  }
  for (Timer &t : timers) t.running = false;
  return HAL_InitTick(uwTickPrio);
}
uint32_t sysclk(void) HAL(RCC_GetSysClockFreq);
uint32_t sysclk(void) { return (uint32_t)sysclk_hz; }
uint32_t hclk(void) HAL(RCC_GetHCLKFreq);
uint32_t hclk(void) { return SystemCoreClock; }
uint32_t pclk1(void) HAL(RCC_GetPCLK1Freq);
uint32_t pclk1(void) { return apb_hz[0]; }
uint32_t pclk2(void) HAL(RCC_GetPCLK2Freq);
uint32_t pclk2(void) { return apb_hz[1]; }

// ---- GPIO, EXTI -----------------------------------------------------------------------------------------------------
static int port_of(const GPIO_TypeDef *g) {
  for (int p = 0; p < PORTS; p++)
    if (ports[p] == g) return p;
  return 0;
}
void gpio_init(GPIO_TypeDef *g, const GPIO_InitTypeDef *init) HAL(GPIO_Init);
void gpio_init(GPIO_TypeDef *g, const GPIO_InitTypeDef *init) {
  const int p = port_of(g);
  const uint32_t pins = init->Pin & 0xFFFF, mode = init->Mode;
  if (mode == GPIO_MODE_OUTPUT_PP || mode == GPIO_MODE_OUTPUT_OD) output[p] |= pins;
  else output[p] &= ~pins;
  pins_changed = true;
  pulled_up[p] = init->Pull == GPIO_PULLUP ? pulled_up[p] | pins : pulled_up[p] & ~pins;
  call();                           // its pins' levels now, before its edges count
  const bool rise = mode == GPIO_MODE_IT_RISING || mode == GPIO_MODE_IT_RISING_FALLING;
  const bool fall = mode == GPIO_MODE_IT_FALLING || mode == GPIO_MODE_IT_RISING_FALLING;
  for (int k = 0; k < 16; k++)
    if (pins >> k & 1 && (rise || fall)) exti[k] = {p, rise, fall};
}
void gpio_deinit(GPIO_TypeDef *g, uint32_t pins) HAL(GPIO_DeInit);
void gpio_deinit(GPIO_TypeDef *g, uint32_t pins) { output[port_of(g)] &= ~pins; }
GPIO_PinState gpio_read(GPIO_TypeDef *g, uint16_t pin) HAL(GPIO_ReadPin);
GPIO_PinState gpio_read(GPIO_TypeDef *g, uint16_t pin) {
  call();
  return g->IDR & pin ? GPIO_PIN_SET : GPIO_PIN_RESET;
}
void gpio_write(GPIO_TypeDef *g, uint16_t pins, GPIO_PinState s) HAL(GPIO_WritePin);
void gpio_write(GPIO_TypeDef *g, uint16_t pins, GPIO_PinState s) {
  outputs();
  if (s == GPIO_PIN_RESET) g->ODR &= ~(uint32_t)pins;
  else g->ODR |= pins;
  call();
}
void gpio_toggle(GPIO_TypeDef *g, uint16_t pins) HAL(GPIO_TogglePin);
void gpio_toggle(GPIO_TypeDef *g, uint16_t pins) {
  outputs();
  g->ODR ^= pins;
  call();
}
void exti_irq(uint16_t pin) HAL(GPIO_EXTI_IRQHandler);
#ifdef EXTI_RPR1_RPIF0              // two callbacks instead of one: G0, H5, U5 ...
extern "C" void HAL_GPIO_EXTI_Rising_Callback(uint16_t pin), HAL_GPIO_EXTI_Falling_Callback(uint16_t pin);
static void exti_callback(uint16_t pin) {
  const int k = __builtin_ctz(pin);
  if (exti[k].port >= 0 && (ports[exti[k].port]->IDR & pin)) HAL_GPIO_EXTI_Rising_Callback(pin);
  else HAL_GPIO_EXTI_Falling_Callback(pin);
}
#else
#define exti_callback HAL_GPIO_EXTI_Callback
#endif
void exti_irq(uint16_t pin) {
  if (!(exti_pending & pin)) return;
  exti_pending &= ~(uint32_t)pin;
#ifdef EXTI_PR_PR0
  EXTI->PR &= ~(uint32_t)pin;
#endif
  exti_callback(pin);
}

// ---- Timers ---------------------------------------------------------------------------------------------------------
#ifdef HAL_TIM_MODULE_ENABLED
extern "C" {
void HAL_TIM_Base_MspInit(TIM_HandleTypeDef *), HAL_TIM_PWM_MspInit(TIM_HandleTypeDef *),
    HAL_TIM_OC_MspInit(TIM_HandleTypeDef *), HAL_TIM_Encoder_MspInit(TIM_HandleTypeDef *),
    HAL_TIM_OnePulse_MspInit(TIM_HandleTypeDef *);
}
static Status tim_init(TIM_HandleTypeDef *h, void (*msp)(TIM_HandleTypeDef *)) {
  if (h->State == HAL_TIM_STATE_RESET) msp(h);
  TIM_TypeDef *r = h->Instance;
  r->PSC = h->Init.Prescaler, r->ARR = h->Init.Period, r->CNT = 0;
  r->CR1 = (r->CR1 & ~(TIM_CR1_CMS | TIM_CR1_DIR)) | h->Init.CounterMode;
  h->State = HAL_TIM_STATE_READY;
  return HAL_OK;
}
#define TIM_INIT(name) \
  Status tim_##name##_init(TIM_HandleTypeDef *h) HAL(TIM_##name##_Init); \
  Status tim_##name##_init(TIM_HandleTypeDef *h) { return tim_init(h, HAL_TIM_##name##_MspInit); }
TIM_INIT(Base) TIM_INIT(PWM) TIM_INIT(OC)
Status tim_one_pulse_init(TIM_HandleTypeDef *h, uint32_t mode) HAL(TIM_OnePulse_Init);
Status tim_one_pulse_init(TIM_HandleTypeDef *h, uint32_t mode) {
  tim_init(h, HAL_TIM_OnePulse_MspInit);
  h->Instance->CR1 |= mode;
  return HAL_OK;
}
Status tim_encoder_init(TIM_HandleTypeDef *h, const TIM_Encoder_InitTypeDef *c) HAL(TIM_Encoder_Init);
Status tim_encoder_init(TIM_HandleTypeDef *h, const TIM_Encoder_InitTypeDef *c) {
  tim_init(h, HAL_TIM_Encoder_MspInit);
  h->Instance->SMCR = (h->Instance->SMCR & ~7u) | (c->EncoderMode & 7);
  return HAL_OK;
}
Status tim_channel(TIM_HandleTypeDef *h, const TIM_OC_InitTypeDef *c, uint32_t channel) HAL(TIM_PWM_ConfigChannel);
Status tim_channel(TIM_HandleTypeDef *h, const TIM_OC_InitTypeDef *c, uint32_t channel) {
  const int k = (int)channel / 4, shift = k & 1 ? 12 : 4;
  if (k > 3) return HAL_OK;
  volatile uint32_t &mode = k > 1 ? h->Instance->CCMR2 : h->Instance->CCMR1;
  mode = (mode & ~(7u << shift)) | (c->OCMode >> 4 & 7) << shift;
  h->Instance->CCER = (h->Instance->CCER & ~(2u << channel)) | (c->OCPolarity & 2) << channel;
  compare(h->Instance, k + 1) = c->Pulse;
  return HAL_OK;
}
Status tim_oc_channel(TIM_HandleTypeDef *h, const TIM_OC_InitTypeDef *c, uint32_t channel) HAL(TIM_OC_ConfigChannel);
Status tim_oc_channel(TIM_HandleTypeDef *h, const TIM_OC_InitTypeDef *c, uint32_t channel) {
  return tim_channel(h, c, channel);
}

// Started: a channel on (enable: its CCER's bits), its interrupt too, its count going; and stopped.
static Status tim_go(TIM_HandleTypeDef *h, uint32_t enable, uint32_t interrupts) {
  TIM_TypeDef *r = h->Instance;
  call();
  r->SR &= ~interrupts;
  r->DIER |= interrupts;
  r->CCER |= enable;
#ifdef TIM_BDTR_MOE
  if (enable && IS_TIM_BREAK_INSTANCE(r)) r->BDTR |= TIM_BDTR_MOE;
#endif
  r->CR1 |= TIM_CR1_CEN;
  h->State = HAL_TIM_STATE_BUSY;
  call();
  return HAL_OK;
}
static Status tim_halt(TIM_HandleTypeDef *h, uint32_t enable, uint32_t interrupts) {
  TIM_TypeDef *r = h->Instance;
  call();
  r->DIER &= ~interrupts;
  r->CCER &= ~enable;
  if (!(r->CCER & 0x5555)) r->CR1 &= ~TIM_CR1_CEN;
  h->State = HAL_TIM_STATE_READY;
  call();
  return HAL_OK;
}
#define TIM_BASE(name, does, interrupts) \
  Status tim_base_##name(TIM_HandleTypeDef *h) HAL(TIM_Base_##name); \
  Status tim_base_##name(TIM_HandleTypeDef *h) { return does(h, 0, interrupts); }
TIM_BASE(Start, tim_go, 0) TIM_BASE(Stop, tim_halt, 0)
TIM_BASE(Start_IT, tim_go, TIM_DIER_UIE) TIM_BASE(Stop_IT, tim_halt, TIM_DIER_UIE)
#define TIM_CHANNEL(name, does, enable, interrupts) \
  Status tim_##name(TIM_HandleTypeDef *h, uint32_t channel) HAL(name); \
  Status tim_##name(TIM_HandleTypeDef *h, uint32_t channel) { return (void)channel, does(h, enable, interrupts); }
#define CC_ON (1u << (channel & 15))
#define CC_IT (TIM_DIER_CC1IE << (channel / 4 & 3))
TIM_CHANNEL(TIM_PWM_Start, tim_go, CC_ON, 0) TIM_CHANNEL(TIM_PWM_Stop, tim_halt, CC_ON, 0)
TIM_CHANNEL(TIM_OC_Start, tim_go, CC_ON, 0) TIM_CHANNEL(TIM_OC_Stop, tim_halt, CC_ON, 0)
TIM_CHANNEL(TIM_PWM_Start_IT, tim_go, CC_ON, CC_IT) TIM_CHANNEL(TIM_PWM_Stop_IT, tim_halt, CC_ON, CC_IT)
TIM_CHANNEL(TIM_OC_Start_IT, tim_go, CC_ON, CC_IT) TIM_CHANNEL(TIM_OC_Stop_IT, tim_halt, CC_ON, CC_IT)
TIM_CHANNEL(TIMEx_PWMN_Start, tim_go, CC_ON << 2, 0) TIM_CHANNEL(TIMEx_PWMN_Stop, tim_halt, CC_ON << 2, 0)
TIM_CHANNEL(TIM_Encoder_Start, tim_go, 0, 0) TIM_CHANNEL(TIM_Encoder_Stop, tim_halt, 0, 0)
TIM_CHANNEL(TIM_Encoder_Start_IT, tim_go, 0, 0) TIM_CHANNEL(TIM_Encoder_Stop_IT, tim_halt, 0, 0)

void tim_irq(TIM_HandleTypeDef *h) HAL(TIM_IRQHandler);
void tim_irq(TIM_HandleTypeDef *h) {
  TIM_TypeDef *r = h->Instance;
  static const HAL_TIM_ActiveChannel active[4] = {HAL_TIM_ACTIVE_CHANNEL_1, HAL_TIM_ACTIVE_CHANNEL_2,
                                                  HAL_TIM_ACTIVE_CHANNEL_3, HAL_TIM_ACTIVE_CHANNEL_4};
  for (int k = 0; k < 4; k++)
    if ((r->SR >> (k + 1) & 1) && (r->DIER >> (k + 1) & 1)) {
      r->SR &= ~(TIM_SR_CC1IF << k);
      h->Channel = active[k];
      HAL_TIM_OC_DelayElapsedCallback(h);
      HAL_TIM_PWM_PulseFinishedCallback(h);
      h->Channel = HAL_TIM_ACTIVE_CHANNEL_CLEARED;
    }
  if ((r->SR & TIM_SR_UIF) && (r->DIER & TIM_DIER_UIE)) {
    r->SR &= ~TIM_SR_UIF;
    HAL_TIM_PeriodElapsedCallback(h);
  }
}
uint32_t tim_read(const TIM_HandleTypeDef *h, uint32_t channel) HAL(TIM_ReadCapturedValue);
uint32_t tim_read(const TIM_HandleTypeDef *h, uint32_t channel) {
  call();
  return compare(h->Instance, (int)channel / 4 + 1);
}
HAL_TIM_StateTypeDef tim_state(const TIM_HandleTypeDef *h) HAL(TIM_Base_GetState);
HAL_TIM_StateTypeDef tim_state(const TIM_HandleTypeDef *h) { return h->State; }
#endif

// ---- ADC ------------------------------------------------------------------------------------------------------------
#ifdef HAL_ADC_MODULE_ENABLED
// Its channels' constants, by their number (some families encode more in them).
static const uint32_t adc_channels[] = {
#ifdef ADC_CHANNEL_0
  ADC_CHANNEL_0,
#else
  0xFFFFFFFF,
#endif
  ADC_CHANNEL_1, ADC_CHANNEL_2, ADC_CHANNEL_3, ADC_CHANNEL_4, ADC_CHANNEL_5, ADC_CHANNEL_6, ADC_CHANNEL_7,
  ADC_CHANNEL_8, ADC_CHANNEL_9, ADC_CHANNEL_10, ADC_CHANNEL_11, ADC_CHANNEL_12, ADC_CHANNEL_13, ADC_CHANNEL_14,
  ADC_CHANNEL_15,
#ifdef ADC_CHANNEL_16
  ADC_CHANNEL_16,
#endif
#ifdef ADC_CHANNEL_17
  ADC_CHANNEL_17,
#endif
#ifdef ADC_CHANNEL_18
  ADC_CHANNEL_18,
#endif
};
static int adc_number(uint32_t channel) {
  for (size_t i = 0; i < sizeof adc_channels / sizeof *adc_channels; i++)
    if (adc_channels[i] == channel) return (int)i;
  return -1;
}
#ifdef ADC_REGULAR_RANK_1
static const uint32_t adc_ranks[] = {ADC_REGULAR_RANK_1, ADC_REGULAR_RANK_2, ADC_REGULAR_RANK_3, ADC_REGULAR_RANK_4,
                                     ADC_REGULAR_RANK_5, ADC_REGULAR_RANK_6, ADC_REGULAR_RANK_7, ADC_REGULAR_RANK_8};
#endif
static struct Adc {
  ADC_HandleTypeDef *h;
  ADC_TypeDef *r;
  int8_t channel[16], injected[4];
  int count, at, trigger;           // its sequence's length, where in it; the timer that starts it (0: software)
  bool on, ready, it, dma;
  uint64_t due;                     // when its next conversion is over
  void *to;                         // its DMA's
  uint32_t length, filled, width;
  bool circular;
  uint32_t last[4];                 // its injected channels'
} adcs[5];

static Adc &adc_of(ADC_HandleTypeDef *h) {
  for (Adc &a : adcs)
    if (a.r == h->Instance || !a.r) {
      if (!a.r) memset(a.channel, -1, sizeof a.channel), memset(a.injected, -1, sizeof a.injected);
      a.h = h, a.r = h->Instance;
      return a;
    }
  return adcs[0];
}
static int adc_index(const ADC_TypeDef *r) {        // ADC1: 1
#ifdef ADC2
  if (r == ADC2) return 2;
#endif
#ifdef ADC3
  if (r == ADC3) return 3;
#endif
#ifdef ADC4
  if (r == ADC4) return 4;
#endif
#ifdef ADC5
  if (r == ADC5) return 5;
#endif
  return 1;
}
static uint32_t noise(void) {
  static uint32_t x = 2463534242u;
  return x ^= x << 13, x ^= x >> 17, x ^= x << 5;
}
static uint32_t adc_sample(const Adc &a, int channel) {
  float top = 4095;
#ifdef ADC_RESOLUTION_10B
  if (a.h->Init.Resolution == ADC_RESOLUTION_10B) top = 1023;
  if (a.h->Init.Resolution == ADC_RESOLUTION_8B) top = 255;
#endif
#ifdef ADC_RESOLUTION_16B
  if (a.h->Init.Resolution == ADC_RESOLUTION_16B) top = 65535;
  if (a.h->Init.Resolution == ADC_RESOLUTION_14B) top = 16383;
#endif
  float share = 0;                  // of its 3.3 V
  for (int i = 0; i < device_count; i++) {
    const Device &d = devices[i];
    if (!d.adc || d.adc != a.r || d.channel != channel) continue;
    if (d.kind == SHARP) share = d.a / ((float)d.mm / 10 + d.b) / 3.3f;
    if (d.kind == BATTERY) share = battery_v * d.a / 3.3f;
    if (d.kind == GYRO) share = (d.a + gyro_dps * d.b / 1000) / 3.3f;
    if (d.kind == REFLECTIVE) {
      const float mm = (float)max(ir_mm[d.sensor], 1);
      const bool lit = !d.emitter.there() || driven(d.emitter) > 0;
      share = 0.01f + (lit && mm < HAL_IR_FAR_MM ? d.a / 4095 * 10000 / (mm * mm) : 0);
    }
    share += ((float)(noise() % 5) - 2) / 4096;
  }
  return (uint32_t)min(max(share * top, 0.0f), top);
}
static uint64_t adc_next(void) {
  uint64_t next = NEVER;
  for (const Adc &a : adcs)
    if (a.on && !(a.ready && !a.dma)) next = min(next, a.due);
  return next;
}
static void adc_convert(Adc &a) {   // a conversion over
  const uint32_t v = adc_sample(a, a.channel[a.at]);
  const_cast<volatile uint32_t &>(a.r->DR) = v;
  a.ready = true;
  a.due += ADC_NS;
  a.at++;
  if (a.dma) {
    if (a.width == 1) ((uint8_t *)a.to)[a.filled] = (uint8_t)v;
    else if (a.width == 2) ((uint16_t *)a.to)[a.filled] = (uint16_t)v;
    else ((uint32_t *)a.to)[a.filled] = v;
    a.filled++;
    if (a.filled == a.length / 2)
      when(0, [](void *h) { HAL_ADC_ConvHalfCpltCallback((ADC_HandleTypeDef *)h); }, a.h);
    if (a.filled == a.length) {
      a.filled = 0;
      if (!a.circular) a.on = a.dma = false;
      when(0, [](void *h) { HAL_ADC_ConvCpltCallback((ADC_HandleTypeDef *)h); }, a.h);
    }
  }
  if (a.at >= a.count) {
    a.at = 0;
    if (a.trigger || !(uint32_t)a.h->Init.ContinuousConvMode) a.on = false;
  }
  if (a.it) {
    const int irq = cube_adc_irq[adc_index(a.r)];
    if (irq >= 0 && irq_enabled[irq]) pend(irq);
    else when(0, [](void *h) { HAL_ADC_ConvCpltCallback((ADC_HandleTypeDef *)h); }, a.h);
  }
}
static void adc_look(void) {
  for (Adc &a : adcs)
    while (a.on && a.due <= now_ns) {
      if (a.ready && !a.dma && !a.it && a.count > 1) break;     // its last channel is not read yet: the next one waits
      adc_convert(a);
    }
}
static void adc_start(Adc &a) {
  a.on = true, a.ready = false, a.at = 0, a.due = now_ns + ADC_NS;
  check_ns = min(check_ns, a.due);
}
static bool triggers_adc(int timer) {
  for (const Adc &a : adcs)
    if (a.r && a.trigger == timer && (a.dma || a.it)) return true;
  return false;
}
static void adc_trigger(int timer) {
  for (Adc &a : adcs)
    if (a.r && a.trigger == timer && (a.dma || a.it) && !a.on) adc_start(a);
}
static int trigger_of(const ADC_HandleTypeDef *h) {
#define TRIGGER(n) if (h->Init.ExternalTrigConv == ADC_EXTERNALTRIGCONV_T##n##_TRGO) return n;
#ifdef ADC_EXTERNALTRIGCONV_T1_TRGO
  TRIGGER(1)
#endif
#ifdef ADC_EXTERNALTRIGCONV_T2_TRGO
  TRIGGER(2)
#endif
#ifdef ADC_EXTERNALTRIGCONV_T3_TRGO
  TRIGGER(3)
#endif
#ifdef ADC_EXTERNALTRIGCONV_T4_TRGO
  TRIGGER(4)
#endif
#ifdef ADC_EXTERNALTRIGCONV_T5_TRGO
  TRIGGER(5)
#endif
#ifdef ADC_EXTERNALTRIGCONV_T6_TRGO
  TRIGGER(6)
#endif
#ifdef ADC_EXTERNALTRIGCONV_T8_TRGO
  TRIGGER(8)
#endif
#ifdef ADC_EXTERNALTRIGCONV_T15_TRGO
  TRIGGER(15)
#endif
  return 0;
}
extern "C" void HAL_ADC_MspInit(ADC_HandleTypeDef *);
Status adc_init(ADC_HandleTypeDef *h) HAL(ADC_Init);
Status adc_init(ADC_HandleTypeDef *h) {
  HAL_ADC_MspInit(h);
  Adc &a = adc_of(h);
  a.count = max((int)h->Init.NbrOfConversion, 1);
#ifdef ADC_SCAN_DISABLE
  if (h->Init.ScanConvMode == ADC_SCAN_DISABLE) a.count = 1;
#elif defined(CUBE_STM32F4) || defined(CUBE_STM32F7)
  if (h->Init.ScanConvMode == DISABLE) a.count = 1;
#endif
  a.trigger = trigger_of(h);
  h->State = HAL_ADC_STATE_READY;
  return HAL_OK;
}
Status adc_channel(ADC_HandleTypeDef *h, const ADC_ChannelConfTypeDef *c) HAL(ADC_ConfigChannel);
Status adc_channel(ADC_HandleTypeDef *h, const ADC_ChannelConfTypeDef *c) {
  Adc &a = adc_of(h);
  const int channel = adc_number(c->Channel);
  call();
#ifdef ADC_RANK_CHANNEL_NUMBER      // no order but the channels' (F0, G0): each one asked for is one more
  if (c->Rank == ADC_RANK_CHANNEL_NUMBER) {
    static uint32_t on[5];
    uint32_t &set = on[&a - adcs];
    set |= 1u << channel;
    a.count = 0;
    for (int k = 0; k < 19; k++)
      if (set >> k & 1) a.channel[a.count++] = (int8_t)k;
    return HAL_OK;
  }
#endif
#ifdef ADC_REGULAR_RANK_1
  for (int k = 0; k < 8; k++)
    if (c->Rank == adc_ranks[k]) a.channel[k] = (int8_t)channel;
#else
  if (c->Rank >= 1 && c->Rank <= 16) a.channel[c->Rank - 1] = (int8_t)channel;
#endif
  return HAL_OK;
}
Status adc_go(ADC_HandleTypeDef *h) HAL(ADC_Start);
Status adc_go(ADC_HandleTypeDef *h) {
  call();
  Adc &a = adc_of(h);
  a.it = a.dma = false;
  adc_start(a);
  return HAL_OK;
}
Status adc_go_it(ADC_HandleTypeDef *h) HAL(ADC_Start_IT);
Status adc_go_it(ADC_HandleTypeDef *h) {
  call();
  Adc &a = adc_of(h);
  a.it = true, a.dma = false;
  if (!a.trigger) adc_start(a);
  return HAL_OK;
}
Status adc_go_dma(ADC_HandleTypeDef *h, uint32_t *to, uint32_t length) HAL(ADC_Start_DMA);
Status adc_go_dma(ADC_HandleTypeDef *h, uint32_t *to, uint32_t length) {
  call();
  Adc &a = adc_of(h);
  if (!length) return HAL_ERROR;
  a.it = false, a.dma = true, a.to = to, a.length = length, a.filled = 0, a.width = 2, a.circular = false;
  if (h->DMA_Handle) {
    a.width = h->DMA_Handle->Init.MemDataAlignment == DMA_MDATAALIGN_BYTE ? 1 :
              h->DMA_Handle->Init.MemDataAlignment == DMA_MDATAALIGN_WORD ? 4 : 2;
    a.circular = h->DMA_Handle->Init.Mode == DMA_CIRCULAR;
  }
  if (!a.trigger) adc_start(a);
  return HAL_OK;
}
#define ADC_STOP(name) \
  Status adc_##name(ADC_HandleTypeDef *h) HAL(ADC_##name); \
  Status adc_##name(ADC_HandleTypeDef *h) { \
    Adc &a = adc_of(h); \
    call(); \
    a.on = a.it = a.dma = false; \
    return HAL_OK; \
  }
ADC_STOP(Stop) ADC_STOP(Stop_IT) ADC_STOP(Stop_DMA)
Status adc_poll(ADC_HandleTypeDef *h, uint32_t timeout) HAL(ADC_PollForConversion);
Status adc_poll(ADC_HandleTypeDef *h, uint32_t timeout) {
  Adc &a = adc_of(h);
  const uint64_t end = now_ns + timeout * MS;
  call();
  while (!a.ready && a.on && now_ns < end) advance(max(a.due, now_ns + 1) - now_ns);
  if (!a.ready) return HAL_TIMEOUT;
  a.due = max(a.due, now_ns + ADC_NS);
  return HAL_OK;
}
uint32_t adc_value(const ADC_HandleTypeDef *h) HAL(ADC_GetValue);
uint32_t adc_value(const ADC_HandleTypeDef *h) {
  call();
  Adc &a = adc_of(const_cast<ADC_HandleTypeDef *>(h));
  const uint32_t v = a.r->DR;
  if (a.ready && !a.dma && a.on) a.due = max(a.due, now_ns + ADC_NS / 2);
  a.ready = false;
  return v;
}
void adc_irq(ADC_HandleTypeDef *h) HAL(ADC_IRQHandler);
void adc_irq(ADC_HandleTypeDef *h) {
  Adc &a = adc_of(h);
  if (a.it && a.ready) HAL_ADC_ConvCpltCallback(h);
}
#ifdef ADC_INJECTED_RANK_1
Status adc_injected(ADC_HandleTypeDef *h, const ADC_InjectionConfTypeDef *c) HAL(ADCEx_InjectedConfigChannel);
Status adc_injected(ADC_HandleTypeDef *h, const ADC_InjectionConfTypeDef *c) {
  static const uint32_t ranks[4] = {ADC_INJECTED_RANK_1, ADC_INJECTED_RANK_2, ADC_INJECTED_RANK_3, ADC_INJECTED_RANK_4};
  for (int k = 0; k < 4; k++)
    if (c->InjectedRank == ranks[k]) adc_of(h).injected[k] = (int8_t)adc_number(c->InjectedChannel);
  return HAL_OK;
}
static void injected_convert(Adc &a) {
  for (int k = 0; k < 4; k++)
    if (a.injected[k] >= 0) a.last[k] = adc_sample(a, a.injected[k]);
}
Status injected_go(ADC_HandleTypeDef *h) HAL(ADCEx_InjectedStart);
Status injected_go(ADC_HandleTypeDef *h) {
  call();
  injected_convert(adc_of(h));
  return HAL_OK;
}
Status injected_go_it(ADC_HandleTypeDef *h) HAL(ADCEx_InjectedStart_IT);
Status injected_go_it(ADC_HandleTypeDef *h) {
  call();
  when(ADC_NS, [](void *with) {
    ADC_HandleTypeDef *hadc = (ADC_HandleTypeDef *)with;
    injected_convert(adc_of(hadc));
    HAL_ADCEx_InjectedConvCpltCallback(hadc);
  }, h);
  return HAL_OK;
}
Status injected_poll(ADC_HandleTypeDef *h, uint32_t timeout) HAL(ADCEx_InjectedPollForConversion);
Status injected_poll(ADC_HandleTypeDef *h, uint32_t timeout) {
  (void)timeout;
  advance(ADC_NS);
  injected_convert(adc_of(h));
  return HAL_OK;
}
uint32_t injected_value(const ADC_HandleTypeDef *h, uint32_t rank) HAL(ADCEx_InjectedGetValue);
uint32_t injected_value(const ADC_HandleTypeDef *h, uint32_t rank) {
  static const uint32_t ranks[4] = {ADC_INJECTED_RANK_1, ADC_INJECTED_RANK_2, ADC_INJECTED_RANK_3, ADC_INJECTED_RANK_4};
  call();
  for (int k = 0; k < 4; k++)
    if (rank == ranks[k]) return adc_of(const_cast<ADC_HandleTypeDef *>(h)).last[k];
  return 0;
}
#endif
#else
static uint64_t adc_next(void) { return NEVER; }
static void adc_look(void) {}
static void adc_trigger(int) {}
static bool triggers_adc(int) { return false; }
#endif

// ---- What is on its SPIs and its I2Cs -------------------------------------------------------------------------------
static int16_t raw(float v) { return (int16_t)lroundf(min(max(v, -32768.0f), 32767.0f)); }
static void measure(Slave &s) {     // an IMU's registers: its turn rate about z (+ to the left), 1 g up, its name
  uint8_t *r = s.regs;
  auto high_first = [&](int at, float v) { r[at] = (uint8_t)(raw(v) >> 8), r[at + 1] = (uint8_t)raw(v); };
  auto low_first = [&](int at, float v) { r[at] = (uint8_t)raw(v), r[at + 1] = (uint8_t)(raw(v) >> 8); };
  if (s.chip == MPU) {
    high_first(0x47, gyro_dps * 32768 / (float)(250 << (r[0x1B] >> 3 & 3)));
    high_first(0x3F, (float)(16384 >> (r[0x1C] >> 3 & 3)));
    r[0x75] = s.id, r[0x3A] = 1, r[0x6B] &= 0x7F;           // data ready; its reset is over
  } else if (s.chip == ICM42) {
    high_first(0x29, gyro_dps * 32768 / (float)(2000 >> (r[0x4F] >> 5)));
    high_first(0x23, (float)(2048 << (r[0x50] >> 5)));
    r[0x75] = s.id, r[0x2D] = 8, r[0x11] &= 0xFE;
  } else {
    const uint8_t c = r[0x11];
    const float mdps = c & 1 ? 140.0f : c & 2 ? 4.375f : 8.75f * (float)(1 << (c >> 2 & 3));
    low_first(0x26, gyro_dps * 1000 / mdps);
    static const float mg[4] = {0.061f, 0.488f, 0.122f, 0.244f};
    low_first(0x2C, 1000 / mg[r[0x10] >> 2 & 3]);
    r[0x0F] = s.id, r[0x1E] = 7, r[0x12] &= 0xFE;
  }
}
static uint16_t angle(const Slave &s, int bits) {           // of the magnet on its encoder
  const double turn = turns(s.side) * s.counts;
  return (uint16_t)((turn - floor(turn)) * (1 << bits));
}
static uint16_t even(uint16_t v) { return (uint16_t)(v | __builtin_parity(v) << 15); }
static uint8_t slave_byte(Slave &s, uint8_t sent) {         // one byte each way, over SPI
  const int n = s.n++;
  if (s.chip == MA730) {
    if (!(n & 1)) s.answer = angle(s, 14) << 2;
    return (uint8_t)(n & 1 ? s.answer : s.answer >> 8);
  }
  if (s.chip == AS5047) {           // 16-bit frames: the answer to a command goes in the next one
    const uint8_t back = (uint8_t)(n & 1 ? s.answer : s.answer >> 8);
    s.command = (uint16_t)(s.command << 8 | sent);
    if (n & 1) {
      const int at = s.command & 0x3FFF;
      s.answer = at == 0x3FFF || at == 0x3FFE ? even(angle(s, 14)) : at == 0x3FFC ? even(0x0180) : 0;
    }
    return back;
  }
  if (!n) {
    s.at = sent & 0x7F, s.read = sent & 0x80;
    measure(s);
    return 0;
  }
  const uint8_t at = s.at++ & 0x7F;
  if (!s.read) s.regs[at] = sent;
  return s.read ? s.regs[at] : 0;
}

#ifdef HAL_SPI_MODULE_ENABLED
extern "C" void HAL_SPI_MspInit(SPI_HandleTypeDef *);
Status spi_init(SPI_HandleTypeDef *h) HAL(SPI_Init);
Status spi_init(SPI_HandleTypeDef *h) {
  if (h->State == HAL_SPI_STATE_RESET) HAL_SPI_MspInit(h);
  h->State = HAL_SPI_STATE_READY;
  return HAL_OK;
}
static int spi_bytes(const SPI_HandleTypeDef *h) {
#ifdef SPI_DATASIZE_9BIT
  return h->Init.DataSize > SPI_DATASIZE_8BIT ? 2 : 1;
#else
  return h->Init.DataSize == SPI_DATASIZE_16BIT ? 2 : 1;
#endif
}
static uint64_t spi_ns(const SPI_HandleTypeDef *h, uint32_t n) {
  static const uint32_t by[8] = {SPI_BAUDRATEPRESCALER_2, SPI_BAUDRATEPRESCALER_4, SPI_BAUDRATEPRESCALER_8,
                                 SPI_BAUDRATEPRESCALER_16, SPI_BAUDRATEPRESCALER_32, SPI_BAUDRATEPRESCALER_64,
                                 SPI_BAUDRATEPRESCALER_128, SPI_BAUDRATEPRESCALER_256};
  int k = 0;
  while (k < 7 && by[k] != h->Init.BaudRatePrescaler) k++;
  return (uint64_t)(n * 8.0 * spi_bytes(h) * (2 << k) * 1e9 / apb_hz[apb_of(h->Instance)]) + 500;
}
static void spi_exchange(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx, uint32_t n) {
  outputs();
  Slave *s = nullptr;
  for (int i = 0; i < slave_count; i++)
    if (slaves[i].bus == h->Instance && (slaves[i].cs < 0 || !out(slaves[i].cs))) s = &slaves[i];
  if (s && s->cs < 0) s->n = 0;
  const bool words = spi_bytes(h) == 2;             // sent from their high byte
  for (uint32_t i = 0; i < n * (words ? 2 : 1); i++) {
    const uint32_t at = words ? i ^ 1 : i;
    const uint8_t back = s ? slave_byte(*s, tx ? tx[at] : 0xFF) : 0xFF;
    if (rx) rx[at] = back;
  }
}
static Status spi_now(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx, uint32_t n) {
  call();
  spi_exchange(h, tx, rx, n);
  advance(spi_ns(h, n));
  return HAL_OK;
}
static Status spi_later(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx, uint32_t n, void (*done)(void *)) {
  call();
  if (h->State != HAL_SPI_STATE_READY) return HAL_BUSY;
  h->State = HAL_SPI_STATE_BUSY;
  spi_exchange(h, tx, rx, n);
  when(spi_ns(h, n), done, h);
  return HAL_OK;
}
#define SPI_DONE(callback) [](void *with) { \
    SPI_HandleTypeDef *h = (SPI_HandleTypeDef *)with; \
    h->State = HAL_SPI_STATE_READY; \
    callback(h); \
  }
Status spi_both(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx, uint16_t n, uint32_t t) HAL(SPI_TransmitReceive);
Status spi_both(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx, uint16_t n, uint32_t) {
  return spi_now(h, tx, rx, n);
}
Status spi_send(SPI_HandleTypeDef *h, const uint8_t *tx, uint16_t n, uint32_t t) HAL(SPI_Transmit);
Status spi_send(SPI_HandleTypeDef *h, const uint8_t *tx, uint16_t n, uint32_t) { return spi_now(h, tx, nullptr, n); }
Status spi_get(SPI_HandleTypeDef *h, uint8_t *rx, uint16_t n, uint32_t t) HAL(SPI_Receive);
Status spi_get(SPI_HandleTypeDef *h, uint8_t *rx, uint16_t n, uint32_t) {      // it sends what rx has
  return spi_now(h, rx, rx, n);
}
#define SPI_LATER(how) \
  Status spi_both_##how(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx, uint16_t n) \
    HAL(SPI_TransmitReceive_##how); \
  Status spi_both_##how(SPI_HandleTypeDef *h, const uint8_t *tx, uint8_t *rx, uint16_t n) { \
    return spi_later(h, tx, rx, n, SPI_DONE(HAL_SPI_TxRxCpltCallback)); \
  } \
  Status spi_send_##how(SPI_HandleTypeDef *h, const uint8_t *tx, uint16_t n) HAL(SPI_Transmit_##how); \
  Status spi_send_##how(SPI_HandleTypeDef *h, const uint8_t *tx, uint16_t n) { \
    return spi_later(h, tx, nullptr, n, SPI_DONE(HAL_SPI_TxCpltCallback)); \
  } \
  Status spi_get_##how(SPI_HandleTypeDef *h, uint8_t *rx, uint16_t n) HAL(SPI_Receive_##how); \
  Status spi_get_##how(SPI_HandleTypeDef *h, uint8_t *rx, uint16_t n) { \
    return spi_later(h, rx, rx, n, SPI_DONE(HAL_SPI_RxCpltCallback)); \
  }
SPI_LATER(IT) SPI_LATER(DMA)
HAL_SPI_StateTypeDef spi_state(const SPI_HandleTypeDef *h) HAL(SPI_GetState);
HAL_SPI_StateTypeDef spi_state(const SPI_HandleTypeDef *h) {
  call();
  return h->State;
}
#endif

#ifdef HAL_I2C_MODULE_ENABLED
extern "C" void HAL_I2C_MspInit(I2C_HandleTypeDef *);
Status i2c_init(I2C_HandleTypeDef *h) HAL(I2C_Init);
Status i2c_init(I2C_HandleTypeDef *h) {
  if (h->State == HAL_I2C_STATE_RESET) HAL_I2C_MspInit(h);
  h->State = HAL_I2C_STATE_READY;
  return HAL_OK;
}
static Slave *i2c_slave(const I2C_HandleTypeDef *h, uint16_t address) {
  for (int i = 0; i < slave_count; i++) {
    const int at = address >> 1, first = slaves[i].chip == LSM ? 0x6A : 0x68;
    if (slaves[i].bus == h->Instance && (at == first || at == first + 1)) return &slaves[i];
  }
  return nullptr;                   // nobody answers
}
static uint64_t i2c_ns(const I2C_HandleTypeDef *h, uint32_t n) {
#ifdef I2C_DUTYCYCLE_2
  return (uint64_t)(n * 9e9 / max(h->Init.ClockSpeed, 10000u));
#else
  (void)h;
  return n * 22500ull;              // at 400 kHz
#endif
}
static Status i2c_do(I2C_HandleTypeDef *h, uint16_t address, int at, uint8_t *data, uint16_t n, bool read) {
  call();
  Slave *s = i2c_slave(h, address);
  if (!s) {
    advance(i2c_ns(h, 1));
    return h->ErrorCode = HAL_I2C_ERROR_AF, HAL_ERROR;
  }
  measure(*s);
  uint16_t i = 0;
  if (at < 0 && !read && n) at = data[i++];
  if (at >= 0) s->at = (uint8_t)(at & 0x7F);
  for (; i < n; i++) {
    uint8_t &r = s->regs[s->at++ & 0x7F];
    if (read) data[i] = r;
    else r = data[i];
  }
  return HAL_OK;
}
static Status i2c_wait(Status s, const I2C_HandleTypeDef *h, uint32_t n) {
  if (s == HAL_OK) advance(i2c_ns(h, n));
  return s;
}
static Status i2c_later(Status s, I2C_HandleTypeDef *h, uint32_t n, void (*done)(void *)) {
  if (s == HAL_OK) h->State = HAL_I2C_STATE_BUSY, when(i2c_ns(h, n), done, h);
  return s;
}
#define I2C_DONE(callback) [](void *with) { \
    I2C_HandleTypeDef *h = (I2C_HandleTypeDef *)with; \
    h->State = HAL_I2C_STATE_READY; \
    callback(h); \
  }
#define I2C_MEM I2C_HandleTypeDef *h, uint16_t address, uint16_t at, uint16_t size, uint8_t *data, uint16_t n
#define I2C_RAW I2C_HandleTypeDef *h, uint16_t address, uint8_t *data, uint16_t n
Status i2c_mem_read(I2C_MEM, uint32_t t) HAL(I2C_Mem_Read);
Status i2c_mem_read(I2C_MEM, uint32_t) {
  return (void)size, i2c_wait(i2c_do(h, address, at, data, n, true), h, n + 3);
}
Status i2c_mem_write(I2C_MEM, uint32_t t) HAL(I2C_Mem_Write);
Status i2c_mem_write(I2C_MEM, uint32_t) {
  return (void)size, i2c_wait(i2c_do(h, address, at, data, n, false), h, n + 2);
}
Status i2c_send(I2C_RAW, uint32_t t) HAL(I2C_Master_Transmit);
Status i2c_send(I2C_RAW, uint32_t) { return i2c_wait(i2c_do(h, address, -1, data, n, false), h, n + 1); }
Status i2c_get(I2C_RAW, uint32_t t) HAL(I2C_Master_Receive);
Status i2c_get(I2C_RAW, uint32_t) { return i2c_wait(i2c_do(h, address, -1, data, n, true), h, n + 1); }
#define I2C_LATER(how) \
  Status i2c_mem_read_##how(I2C_MEM) HAL(I2C_Mem_Read_##how); \
  Status i2c_mem_read_##how(I2C_MEM) { \
    (void)size; \
    return i2c_later(i2c_do(h, address, at, data, n, true), h, n + 3, I2C_DONE(HAL_I2C_MemRxCpltCallback)); \
  } \
  Status i2c_mem_write_##how(I2C_MEM) HAL(I2C_Mem_Write_##how); \
  Status i2c_mem_write_##how(I2C_MEM) { \
    (void)size; \
    return i2c_later(i2c_do(h, address, at, data, n, false), h, n + 2, I2C_DONE(HAL_I2C_MemTxCpltCallback)); \
  } \
  Status i2c_send_##how(I2C_RAW) HAL(I2C_Master_Transmit_##how); \
  Status i2c_send_##how(I2C_RAW) { \
    return i2c_later(i2c_do(h, address, -1, data, n, false), h, n + 1, I2C_DONE(HAL_I2C_MasterTxCpltCallback)); \
  } \
  Status i2c_get_##how(I2C_RAW) HAL(I2C_Master_Receive_##how); \
  Status i2c_get_##how(I2C_RAW) { \
    return i2c_later(i2c_do(h, address, -1, data, n, true), h, n + 1, I2C_DONE(HAL_I2C_MasterRxCpltCallback)); \
  }
I2C_LATER(IT) I2C_LATER(DMA)
Status i2c_ready(I2C_HandleTypeDef *h, uint16_t address, uint32_t trials, uint32_t t) HAL(I2C_IsDeviceReady);
Status i2c_ready(I2C_HandleTypeDef *h, uint16_t address, uint32_t, uint32_t) {
  advance(i2c_ns(h, 1));
  return i2c_slave(h, address) ? HAL_OK : HAL_ERROR;
}
HAL_I2C_StateTypeDef i2c_state(const I2C_HandleTypeDef *h) HAL(I2C_GetState);
HAL_I2C_StateTypeDef i2c_state(const I2C_HandleTypeDef *h) {
  call();
  return h->State;
}
#endif

#ifndef HAL_UART_RECEPTION_TOIDLE       // a HAL from before it
#define HAL_UARTEx_RxEventCallback(h, n) HAL_UART_RxCpltCallback(h)
#endif
// ---- Its serial port: every UART's ----------------------------------------------------------------------------------
static int rx_byte(void) {
  if (!rx_len) return -1;
  const int c = (uint8_t)rx[rx_head];
  rx_head = (rx_head + 1) % sizeof rx, rx_len--;
  return c;
}
#ifdef HAL_UART_MODULE_ENABLED
static struct { UART_HandleTypeDef *h; uint8_t *to; uint16_t n, got; bool idle; } receiving;
static uint64_t uart_ns(const UART_HandleTypeDef *h, uint32_t n) {
  return n * 10000000000ull / max(h->Init.BaudRate, 300u);
}
static void uart_look(void) {
  auto &r = receiving;
  const uint16_t before = r.got;
  while (r.h && rx_len) {
    r.to[r.got++] = (uint8_t)rx_byte();
    if (r.got < r.n) continue;
    UART_HandleTypeDef *h = r.h;
    r.h = nullptr;
    if (r.idle) when(0, [](void *w) { HAL_UARTEx_RxEventCallback((UART_HandleTypeDef *)w, receiving.got); }, h);
    else when(0, [](void *w) { HAL_UART_RxCpltCallback((UART_HandleTypeDef *)w); }, h);
    return;
  }
  if (r.h && r.idle && r.got != before) {
    UART_HandleTypeDef *h = r.h;
    r.h = nullptr;
    when(0, [](void *w) { HAL_UARTEx_RxEventCallback((UART_HandleTypeDef *)w, receiving.got); }, h);
  }
}
extern "C" void HAL_UART_MspInit(UART_HandleTypeDef *);
Status uart_init(UART_HandleTypeDef *h) HAL(UART_Init);
Status uart_init(UART_HandleTypeDef *h) {
  HAL_UART_MspInit(h);
  h->gState = h->RxState = HAL_UART_STATE_READY;
  return HAL_OK;
}
Status uart_half(UART_HandleTypeDef *h) HAL(HalfDuplex_Init);
Status uart_half(UART_HandleTypeDef *h) { return uart_init(h); }
Status uart_send(UART_HandleTypeDef *h, const uint8_t *data, uint16_t n, uint32_t t) HAL(UART_Transmit);
Status uart_send(UART_HandleTypeDef *h, const uint8_t *data, uint16_t n, uint32_t) {
  call();
  for (int i = 0; i < n; i++)
    if (data[i] != '\r') putchar(data[i]);
  advance(uart_ns(h, n));
  return HAL_OK;
}
#define UART_LATER(how) \
  Status uart_send_##how(UART_HandleTypeDef *h, const uint8_t *data, uint16_t n) HAL(UART_Transmit_##how); \
  Status uart_send_##how(UART_HandleTypeDef *h, const uint8_t *data, uint16_t n) { \
    call(); \
    if (h->gState != HAL_UART_STATE_READY) return HAL_BUSY; \
    h->gState = HAL_UART_STATE_BUSY_TX; \
    for (int i = 0; i < n; i++) \
      if (data[i] != '\r') putchar(data[i]); \
    when(uart_ns(h, n), [](void *w) { \
      ((UART_HandleTypeDef *)w)->gState = HAL_UART_STATE_READY; \
      HAL_UART_TxCpltCallback((UART_HandleTypeDef *)w); \
    }, h); \
    return HAL_OK; \
  } \
  Status uart_get_##how(UART_HandleTypeDef *h, uint8_t *to, uint16_t n) HAL(UART_Receive_##how); \
  Status uart_get_##how(UART_HandleTypeDef *h, uint8_t *to, uint16_t n) { \
    receiving = {h, to, n, 0, false}; \
    uart_look(); \
    return HAL_OK; \
  } \
  Status uart_idle_##how(UART_HandleTypeDef *h, uint8_t *to, uint16_t n) HAL(UARTEx_ReceiveToIdle_##how); \
  Status uart_idle_##how(UART_HandleTypeDef *h, uint8_t *to, uint16_t n) { \
    receiving = {h, to, n, 0, true}; \
    uart_look(); \
    return HAL_OK; \
  }
UART_LATER(IT) UART_LATER(DMA)
Status uart_get(UART_HandleTypeDef *h, uint8_t *to, uint16_t n, uint32_t timeout) HAL(UART_Receive);
Status uart_get(UART_HandleTypeDef *h, uint8_t *to, uint16_t n, uint32_t timeout) {
  const uint32_t start = uwTick;
  call();
  for (int i = 0; i < n; i++) {
    while (!rx_len) {
      if (timeout != HAL_MAX_DELAY && uwTick - start >= timeout) return HAL_TIMEOUT;
      cube_wait();
    }
    to[i] = (uint8_t)rx_byte();
    advance(uart_ns(h, 1));
  }
  return HAL_OK;
}
HAL_UART_StateTypeDef uart_state(const UART_HandleTypeDef *h) HAL(UART_GetState);
HAL_UART_StateTypeDef uart_state(const UART_HandleTypeDef *h) {
  call();
  return h->gState;
}
#else
static void uart_look(void) {}
#endif
extern "C" void MX_USB_DEVICE_Init(void) {}
extern "C" uint8_t CDC_Transmit_FS(uint8_t *data, uint16_t n) {
  call();
  for (int i = 0; i < n; i++)
    if (data[i] != '\r') putchar(data[i]);
  return 0;
}

// ---- Its flash: blank (0xFF) each time it is switched on ------------------------------------------------------------
#ifdef HAL_FLASH_MODULE_ENABLED
static bool in_flash(uintptr_t at, uint32_t n) { return at >= 0x08000000 && at + n <= 0x08200000; }
Status flash_program(uint32_t type, uint32_t at, uint64_t data) HAL(FLASH_Program);
Status flash_program(uint32_t type, uint32_t at, uint64_t data) {
  uint32_t n = 8;
#ifdef FLASH_TYPEPROGRAM_BYTE
  if (type == FLASH_TYPEPROGRAM_BYTE) n = 1;
#endif
#ifdef FLASH_TYPEPROGRAM_HALFWORD
  if (type == FLASH_TYPEPROGRAM_HALFWORD) n = 2;
#endif
#ifdef FLASH_TYPEPROGRAM_WORD
  if (type == FLASH_TYPEPROGRAM_WORD) n = 4;
#endif
#ifdef FLASH_TYPEPROGRAM_DOUBLEWORD
  if (type == FLASH_TYPEPROGRAM_DOUBLEWORD) n = 8;
#endif
  if (!in_flash(at, n)) return HAL_ERROR;
  uint8_t *to = (uint8_t *)(uintptr_t)at;
  for (uint32_t i = 0; i < n; i++) to[i] &= (uint8_t)(data >> (8 * i));       // it only clears bits
  advance(16000);
  return HAL_OK;
}
#if defined(CUBE_STM32F4) || defined(CUBE_STM32F1) || defined(CUBE_STM32F0) || defined(CUBE_STM32F3) || \
    defined(CUBE_STM32G4) || defined(CUBE_STM32G0) || defined(CUBE_STM32L4)
Status flash_erase(FLASH_EraseInitTypeDef *e, uint32_t *error) HAL(FLASHEx_Erase);
Status flash_erase(FLASH_EraseInitTypeDef *e, uint32_t *error) {
  uint32_t at, n;
#if defined(CUBE_STM32F4)
  at = 0x08000000, n = 0;
  for (uint32_t k = 0; k < e->Sector + e->NbSectors; k++) {
    const uint32_t size = k % 12 < 4 ? 0x4000 : k % 12 == 4 ? 0x10000 : 0x20000;
    if (k < e->Sector) at += size;
    else n += size;
  }
#elif defined(CUBE_STM32F1) || defined(CUBE_STM32F0) || defined(CUBE_STM32F3)
  at = e->PageAddress, n = e->NbPages * FLASH_PAGE_SIZE;
#else
  at = 0x08000000 + e->Page * FLASH_PAGE_SIZE, n = e->NbPages * FLASH_PAGE_SIZE;
#endif
  *error = 0xFFFFFFFF;
  if (!in_flash(at, n)) return HAL_ERROR;
  memset((void *)(uintptr_t)at, 0xFF, n);
  advance(20 * MS);
  return HAL_OK;
}
#endif
#endif
