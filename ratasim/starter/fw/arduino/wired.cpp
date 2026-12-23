// An Arduino sketch on the starter robot: the Arduino core on ratasim's HAL (../hal.h), its pins wired to the robot's
// motors, encoders and sensors as the sketch's wiring.h says. It runs setup(), then loop() for good.
//
// Time: its own clock (now_ns), moved by the sketch's waits and by what its calls cost on an ATmega328P (below);
// computation takes none. The events in it happen at their times, their interrupts in the middle of whatever the
// sketch was doing: each encoder's edges (spread evenly over the millisecond after the one they were turned in),
// the timers' (compare match and overflow), pin changes. Each millisecond the motors take their pins' duty, and
// the robot's sensors are read.
#include <Arduino.h>
#include "Wire.h"
#include "TimerOne.h"
#include "print.h"
#include "hal.h"

void setup(void);
void loop(void);
extern "C" int hal_own_clock;       // hal_sim.c: its functions do not give back control, this file's clock does

#define PINS 64
#define LOOP_PASS_NS 1000
#define DIGITAL_NS 4000             // digitalRead, digitalWrite
#define CLOCK_READ_NS 1500          // millis, micros
#define ANALOG_NS 8000              // analogRead's beside its conversion (convert_ns)
#define REGISTER_NS 125
#define ISR_NS 3000                 // an interrupt's entry and return, attachInterrupt's
#define MS 1000000ull
#define NEVER (~0ull)

static uint64_t now_ns;
static uint32_t ms_done;            // whole milliseconds of the robot's run so far
static bool interrupts_on = true, in_isr;

// ---- What is on each pin: wiring.h ------------------------------------------------------------------------------
enum Kind { NOTHING, MOTOR_PINS, ENCODER, SHARP, REFLECTIVE, DIGITAL_IR, ECHO, BUTTON, BATTERY };
struct Pin {
  uint8_t kind, mode, level;        // its mode and its output level, as the sketch sets them
  float duty;                       // its PWM's, or -1: its level
  int8_t sensor, channel, emitter;  // the HAL's sensor; an encoder's side and channel; an emitter's pin
  float a, b;                       // its device's numbers
  int every_ms, mm;                 // a Sharp's: how often it measures, its last measure
};
static Pin pins[PINS];
static struct Motor { int in1, in2, pwm, dir, forward; } motors[2] = {{-1, -1, -1, -1, 1}, {-1, -1, -1, -1, 1}};
static struct Wheel { int a, b; int32_t pos, target; uint64_t from; int n, k; } wheels[2] = {{-1, -1}, {-1, -1}};
static int led_pin = LED_BUILTIN, fan_pin = -1, standby_pin = -1, imu;
static bool avr = true;             // an ATmega328P: its PWM, its timers'
static float supply_v = 5, analog_max = 1023, pwm_max = 255;
static int ir_mm[HAL_IR_COUNT], button_down;
static float gyro_dps, battery_v;

static Pin &at(int pin) {
  static Pin none;
  return pin >= 0 && pin < PINS ? pins[pin] : none;
}
static void device(int pin, Kind kind, int sensor, float a, float b, int emitter = -1) {
  Pin &p = at(pin);
  p.kind = kind, p.sensor = (int8_t)sensor, p.a = a, p.b = b, p.emitter = (int8_t)emitter;
}
namespace wire {        // wiring.h's words
enum { LEFT = HAL_LEFT, RIGHT = HAL_RIGHT, FL = HAL_FL, SL = HAL_SL, SR = HAL_SR, FR = HAL_FR };
struct Sharp { float k, c; int ms; };       // volts = k / (cm + c), a measure every ms: near their datasheets' curves
static const Sharp GP2Y0A51 = {6.46f, 1.15f, 17}, GP2Y0A41 = {12.0f, 0.44f, 17}, GP2Y0A21 = {33.7f, 4.74f, 38};
static void board(float volts, int bits) { avr = false, supply_v = volts, analog_max = (float)((1 << bits) - 1); }
static void motor(int side, int in1, int in2) { motors[side] = {in1, in2, -1, -1, 1}; }
static void motor(int side, int pwm, int in1, int in2) { motors[side] = {in1, in2, pwm, -1, 1}; }
static void motor_dir(int side, int pwm, int dir, int forward = HIGH) { motors[side] = {-1, -1, pwm, dir, forward}; }
static void standby(int pin) { standby_pin = pin; }
static void encoder(int side, int a, int b) {
  wheels[side].a = a, wheels[side].b = b;
  at(a).kind = at(b).kind = ENCODER;
  at(a).sensor = at(b).sensor = (int8_t)side;
  at(b).channel = 1;
}
static void sharp(int sensor, int pin, Sharp s = GP2Y0A51) {
  device(pin, SHARP, sensor, s.k, s.c);
  at(pin).every_ms = s.ms, at(pin).mm = HAL_IR_FAR_MM;
}
static void reflective(int sensor, int pin, int emitter = -1, float counts_at_100_mm = 200) {
  device(pin, REFLECTIVE, sensor, counts_at_100_mm, 0, emitter);
}
static void digital_ir(int sensor, int pin, float mm) { device(pin, DIGITAL_IR, sensor, mm, 0); }
static void ultrasonic(int sensor, int trig, int echo) { device(echo, ECHO, sensor, 0, 0, trig); }
static void button(int pin, int pressed = LOW) { device(pin, BUTTON, 0, (float)pressed, 0); }
static void battery(int pin, float ratio) { device(pin, BATTERY, 0, ratio, 0); }
static void mpu6050(void) { imu = 1; }
static void led(int pin) { led_pin = pin; }
static void fan(int pin) { fan_pin = pin; }
__attribute__((used)) static void unused(void) {
  (void)board, (void)motor_dir, (void)standby, (void)encoder, (void)sharp, (void)reflective, (void)digital_ir;
  (void)ultrasonic, (void)button, (void)battery, (void)mpu6050, (void)led, (void)fan;
}
static void all(void) {
#include "wiring.h"
}
}  // namespace wire

static float timer_duty(int pin);
static float driven(int pin) {      // 0..1
  const Pin &p = at(pin);
  const float timer = p.duty < 0 && p.mode == OUTPUT ? timer_duty(pin) : -1;
  return p.duty >= 0 ? p.duty : timer >= 0 ? timer : p.level;
}
static void drive(void) {
  float u[2];
  for (int s = 0; s < 2; s++) {
    const Motor &m = motors[s];
    if (m.dir >= 0) u[s] = driven(m.pwm) * (at(m.dir).level == m.forward ? 1 : -1);
    else u[s] = (driven(m.in1) - driven(m.in2)) * (m.pwm >= 0 ? driven(m.pwm) : 1);
    if (standby_pin >= 0 && !at(standby_pin).level) u[s] = 0;
  }
  hal_motors((int)lroundf(u[0] * HAL_DUTY_MAX), (int)lroundf(u[1] * HAL_DUTY_MAX));
  hal_led(driven(led_pin) > 0);
  if (fan_pin >= 0) hal_fan((int)(driven(fan_pin) * HAL_DUTY_MAX));
}

// ---- Interrupts -------------------------------------------------------------------------------------------------
#define VECTORS(X) X(INT0_vect) X(INT1_vect) X(PCINT0_vect) X(PCINT1_vect) X(PCINT2_vect) \
  X(TIMER2_COMPA_vect) X(TIMER2_COMPB_vect) X(TIMER2_OVF_vect) X(TIMER1_COMPA_vect) X(TIMER1_COMPB_vect) \
  X(TIMER1_OVF_vect) X(TIMER0_COMPA_vect) X(TIMER0_COMPB_vect) X(TIMER0_OVF_vect) X(ADC_vect)
#define DECLARE(v) extern "C" __attribute__((weak)) void v(void);
#define NAME(v) IRQ_##v,
#define HANDLER(v) v,
VECTORS(DECLARE)
enum { VECTORS(NAME) IRQS };        // by priority
static void (*const vectors[IRQS])(void) = {VECTORS(HANDLER)};
static bool pending[IRQS], pin_pending[PINS];
static struct { void (*f)(void); int mode; } on_pin[PINS];
static struct Every { uint64_t ns, next; void (*f)(void); bool due; } every[2] = {{0, NEVER}, {0, NEVER}};
static uint16_t regs[SIM_REGS];

static void run_isr(void (*f)(void)) {
  in_isr = true, interrupts_on = false;
  now_ns += ISR_NS;
  f();
  in_isr = false, interrupts_on = true;
}
static void dispatch(void) {
  for (bool again = true; again && interrupts_on && !in_isr;) {
    again = false;
    for (int p = 0; p < PINS; p++)
      if (pin_pending[p]) {
        pin_pending[p] = false, again = true;
        if (on_pin[p].f) run_isr(on_pin[p].f);
      }
    for (int i = 0; i < IRQS; i++)
      if (pending[i]) {
        pending[i] = false, again = true;
        if (vectors[i]) run_isr(vectors[i]);
      }
    for (Every &e : every)
      if (e.due) {
        e.due = false, again = true;
        if (e.f) run_isr(e.f);
      }
  }
}
static bool wants(int mode, int level) {
  return mode == CHANGE || (mode == RISING && level) || (mode == FALLING && !level);
}
static void pin_changed(int pin, int level) {
  if (pin < 0 || pin >= PINS) return;
  if (on_pin[pin].f && wants(on_pin[pin].mode, level)) pin_pending[pin] = true;
  for (int i = 0; i < 2; i++)       // EICRA's senses: 1 any change, 2 falling, 3 rising
    if (pin == 2 + i && (regs[SIM_EIMSK] >> i & 1)) {
      const int sense = regs[SIM_EICRA] >> (2 * i) & 3;
      if (sense == 1 || (sense == 2 && !level) || (sense == 3 && level)) pending[IRQ_INT0_vect + i] = true;
    }
  const int group = pin < 8 ? 2 : pin < 14 ? 0 : 1, bit = pin < 8 ? pin : pin < 14 ? pin - 8 : pin - 14;
  if (pin < 20 && (regs[SIM_PCICR] >> group & 1) && (regs[SIM_PCMSK0 + group] >> bit & 1))
    pending[IRQ_PCINT0_vect + group] = true;
}

// ---- Timers 0, 1 and 2 --------------------------------------------------------------------------------------------
// Each one's count goes from 0 at zero up to its top and back to 0, or down to it (phase correct PWM). Its interrupts:
// at its match with OCRnA and OCRnB (twice, up and down), and as it is back at 0.
static struct Timer {
  int a, b, count, ocr[2], mask, irq, pin[2];       // registers; its first interrupt (COMPA, COMPB, OVF); its PWM's pins
  uint64_t zero, done;                              // ns; its matches up to done are told
} timers[3] = {
  {SIM_TCCR0A, SIM_TCCR0B, SIM_TCNT0, {SIM_OCR0A, SIM_OCR0B}, SIM_TIMSK0, IRQ_TIMER0_COMPA_vect, {6, 5}, 0, 0},
  {SIM_TCCR1A, SIM_TCCR1B, SIM_TCNT1, {SIM_OCR1A, SIM_OCR1B}, SIM_TIMSK1, IRQ_TIMER1_COMPA_vect, {9, 10}, 0, 0},
  {SIM_TCCR2A, SIM_TCCR2B, SIM_TCNT2, {SIM_OCR2A, SIM_OCR2B}, SIM_TIMSK2, IRQ_TIMER2_COMPA_vect, {11, 3}, 0, 0}};
enum Way { NORMAL, CTC, FAST, PHASE };
struct Mode { Way way; uint32_t top; };
static Mode mode_of(const Timer &t) {
  const int wgm = (regs[t.a] & 3) | (regs[t.b] >> 1 & 12);      // WGMn1, WGMn0; WGM13, WGM12, or WGMn2 as WGM12
  const uint32_t ocr = regs[t.ocr[0]], icr = regs[SIM_ICR1];
  if (&t != &timers[1]) {
    const Mode of[8] = {{NORMAL, 255}, {PHASE, 255}, {CTC, ocr}, {FAST, 255}, {}, {PHASE, ocr}, {}, {FAST, ocr}};
    return of[wgm & 7];
  }
  const Mode of[16] = {{NORMAL, 65535}, {PHASE, 255}, {PHASE, 511}, {PHASE, 1023}, {CTC, ocr}, {FAST, 255}, {FAST, 511},
                       {FAST, 1023}, {PHASE, icr}, {PHASE, ocr}, {PHASE, icr}, {PHASE, ocr}, {CTC, icr}, {},
                       {FAST, icr}, {FAST, ocr}};
  return of[wgm];
}
static uint32_t prescaler(const Timer &t) {     // 0: stopped
  static const uint16_t p01[8] = {0, 1, 8, 64, 256, 1024, 0, 0}, p2[8] = {0, 1, 8, 32, 64, 128, 256, 1024};
  return (&t == &timers[2] ? p2 : p01)[regs[t.b] & 7];
}
static uint64_t ticks_ns(const Timer &t, uint64_t n) { return n * prescaler(t) * 125 / 2; }     // 62.5 ns at 16 MHz
static uint32_t period(const Mode &m) { return m.way == PHASE ? max(2 * m.top, 1u) : m.top + 1; }
static uint64_t match_at(const Timer &t, const Mode &m, int which) {        // 0, 1: A, B; 2, 3: on the way down
  const uint32_t ocr = regs[t.ocr[which & 1]];
  if (ocr > m.top || (which > 1 && m.way != PHASE)) return NEVER;
  return t.zero + ticks_ns(t, which > 1 ? 2 * m.top - ocr : ocr + (m.way != PHASE));
}
static uint64_t timer_next(const Timer &t) {
  if (!(regs[t.mask] & 7) || !prescaler(t)) return NEVER;
  const Mode m = mode_of(t);
  uint64_t next = t.zero + ticks_ns(t, period(m));
  for (int i = 0; i < 4; i++) {
    const uint64_t at_ns = match_at(t, m, i);
    if (at_ns > t.done) next = min(next, at_ns);
  }
  return next;
}
static void timer_event(Timer &t) {
  const Mode m = mode_of(t);
  const uint64_t wrap = t.zero + ticks_ns(t, period(m));
  for (int i = 0; i < 4; i++) {
    const uint64_t at_ns = match_at(t, m, i);
    if (at_ns > t.done && at_ns <= now_ns && (regs[t.mask] >> (1 + (i & 1)) & 1)) pending[t.irq + (i & 1)] = true;
  }
  t.done = now_ns;
  if (wrap > now_ns) return;
  if (m.way != CTC && (regs[t.mask] & 1)) pending[t.irq + 2] = true;
  t.zero = wrap;
}
static uint16_t timer_count(const Timer &t) {
  if (!prescaler(t)) return regs[t.count];
  const Mode m = mode_of(t);
  const uint32_t n = (uint32_t)((now_ns - t.zero) * 2 / 125 / prescaler(t) % period(m));
  return (uint16_t)(m.way == PHASE && n > m.top ? 2 * m.top - n : n);
}
static void timer_set(Timer &t, uint32_t count) {
  regs[t.count] = (uint16_t)count;
  t.zero = now_ns - min(now_ns, ticks_ns(t, count));
  t.done = now_ns;
}
// Its PWM on one of its pins, 0..1, or -1: not connected to it (COMnx1, COMnx0).
static float timer_duty(int pin) {
  for (const Timer &t : timers)
    for (int i = 0; i < 2; i++) {
      const int com = regs[t.a] >> (6 - 2 * i) & 3;
      if (!avr || pin != t.pin[i] || com < 2) continue;
      const Mode m = mode_of(t);
      if (m.way == NORMAL || m.way == CTC) return com == 3;     // cleared, or set, at its match: no PWM
      const float duty = m.top ? min((float)regs[t.ocr[i]] / (float)m.top, 1.0f) : 0;
      return com == 3 ? 1 - duty : duty;
    }
  return -1;
}
static bool connect(int pin, int value) {           // analogWrite's, as the core does it: value < 0, not connected
  for (Timer &t : timers)
    for (int i = 0; i < 2; i++)
      if (avr && pin == t.pin[i]) {
        const int com = 2 << (6 - 2 * i);
        regs[t.a] = (uint16_t)(value < 0 ? regs[t.a] & ~(3 << (6 - 2 * i)) : regs[t.a] | com);
        if (value >= 0) regs[t.ocr[i]] = (uint16_t)value;
        return true;
      }
  return false;
}
// millis(), micros() and delay() count timer 0's overflows: with another prescaler than the core's 64, at another pace.
static uint64_t clock_ns, clock_from;
static uint64_t clock_now(void) {
  const uint32_t p = prescaler(timers[0]);
  return clock_ns + (p ? (now_ns - clock_from) * 64 / p : 0);
}
void sim_every(int which, uint64_t ns, void (*f)(void)) {
  every[which] = {ns, f && ns ? now_ns + ns : NEVER, f, false};
}

// ---- Its clock ----------------------------------------------------------------------------------------------------
static char rx[512];
static uint32_t rx_head, rx_len;
static void new_ms(void) {
  drive();
  hal_delay_ms(1);
  ms_done++;
  for (int i = 0; i < HAL_IR_COUNT; i++) ir_mm[i] = hal_ir_mm(i);
  for (Pin &p : pins)
    if (p.kind == SHARP && ms_done % (uint32_t)p.every_ms == 0) p.mm = ir_mm[p.sensor];
  gyro_dps = hal_gyro_dps(), battery_v = (float)hal_battery_mv() / 1000;
  for (int c; rx_len < sizeof(rx) && (c = hal_getchar()) >= 0; rx_len++) rx[(rx_head + rx_len) % sizeof(rx)] = (char)c;
  if (hal_button() != button_down) {
    button_down = !button_down;
    for (int p = 0; p < PINS; p++)
      if (pins[p].kind == BUTTON) pin_changed(p, button_down == (int)pins[p].a);
  }
  for (int s = 0; s < 2; s++) {
    Wheel &w = wheels[s];
    w.target = hal_encoder(s), w.from = now_ns, w.n = abs(w.target - w.pos), w.k = 0;
  }
}
static uint64_t edge_at(const Wheel &w) { return w.k < w.n ? w.from + (2 * w.k + 1) * MS / (2 * w.n) : NEVER; }
static int encoder_level(const Wheel &w, int channel) {     // forward, A leads B
  const int i = w.pos & 3;
  return channel ? i == 2 || i == 3 : i == 1 || i == 2;
}
static uint64_t next_event(void) {
  uint64_t t = (ms_done + 1) * MS;
  for (const Wheel &w : wheels) t = min(t, edge_at(w));
  for (const Timer &tm : timers) t = min(t, timer_next(tm));
  for (const Every &e : every) t = min(t, e.next);
  return t;
}
static void events(void) {
  if ((ms_done + 1) * MS <= now_ns) new_ms();
  for (Wheel &w : wheels)
    if (edge_at(w) <= now_ns) {
      const int a = encoder_level(w, 0);
      w.pos += w.target > w.pos ? 1 : -1, w.k++;
      if (encoder_level(w, 0) != a) pin_changed(w.a, !a);
      else pin_changed(w.b, encoder_level(w, 1));
    }
  for (Timer &t : timers)
    if (timer_next(t) <= now_ns) timer_event(t);
  for (Every &e : every)
    if (e.next <= now_ns) e.due = true, e.next += e.ns;
}
// The sketch's work takes ns, and its interrupts' in the meantime on top (not in a wait for the clock).
static void spend(uint64_t ns, bool by_clock = false) {
  if (in_isr) {
    now_ns += ns;
    return;
  }
  dispatch();
  uint64_t end = now_ns + ns;
  for (uint64_t t; (t = next_event()) <= end;) {
    if (t > now_ns) now_ns = t;
    const uint64_t start = now_ns;
    events();
    dispatch();
    if (!by_clock) end += now_ns - start;
  }
  now_ns = max(now_ns, end);
}

int main(void) {
  hal_own_clock = 1;
  for (Pin &p : pins) p.duty = -1, p.emitter = -1;
  wire::all();
  regs[SIM_TCCR0A] = _BV(WGM01) | _BV(WGM00), regs[SIM_TCCR0B] = _BV(CS01) | _BV(CS00);
  regs[SIM_TCCR1A] = _BV(WGM10), regs[SIM_TCCR1B] = _BV(CS11) | _BV(CS10);        // the core's init(): PWM at 64
  regs[SIM_TCCR2A] = _BV(WGM20), regs[SIM_TCCR2B] = _BV(CS22);
  regs[SIM_ADCSRA] = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
  spend(MS);
  for (Wheel &w : wheels) w.pos = w.target, w.n = 0;
  setup();
  for (;;) {
    loop();
    spend(LOOP_PASS_NS);
  }
}

unsigned long millis(void) {
  spend(CLOCK_READ_NS);
  return (unsigned long)(uint32_t)(clock_now() / MS);
}
unsigned long micros(void) {
  spend(CLOCK_READ_NS);
  return (unsigned long)(uint32_t)(clock_now() / 1000);
}
void delay(unsigned long ms) {
  const uint32_t p = prescaler(timers[0]);
  while (!p) spend(MS);             // its clock stopped: for good
  spend(ms * MS * p / 64, true);
}
void delayMicroseconds(unsigned int us) { spend(us * 1000ull); }
void yield(void) { spend(LOOP_PASS_NS); }
void sim_sei(void) {
  if (in_isr) return;       // no interrupt inside another
  interrupts_on = true;
  dispatch();
}
void sim_cli(void) { interrupts_on = false; }
void attachInterrupt(uint8_t number, void (*isr)(void), int mode) {
  const int pin = number >= 100 ? number - 100 : number < 2 ? number + 2 : number;
  if (pin < PINS) on_pin[pin] = {isr, mode};
}
void detachInterrupt(uint8_t number) { attachInterrupt(number, nullptr, 0); }

// ---- Pins ---------------------------------------------------------------------------------------------------------
static int levels(int pin) {        // what a pin reads
  const Pin &p = at(pin);
  switch (p.kind) {
    case ENCODER: return encoder_level(wheels[p.sensor], p.channel);
    case BUTTON: return button_down ? (int)p.a : !(int)p.a;
    case DIGITAL_IR: return ir_mm[p.sensor] > p.a;         // LOW: a wall
  }
  return p.mode == OUTPUT ? p.level : p.mode == INPUT_PULLUP;
}
void pinMode(uint8_t pin, uint8_t mode) { at(pin).mode = mode; }
static void set_level(int pin, int level) {
  Pin &p = at(pin);
  p.level = level != 0, p.duty = -1;
  connect(pin, -1);
  if (p.mode == INPUT && level) p.mode = INPUT_PULLUP;     // an AVR's
}
void digitalWrite(uint8_t pin, uint8_t level) {
  spend(DIGITAL_NS);
  set_level(pin, level);
}
int digitalRead(uint8_t pin) {
  spend(DIGITAL_NS);
  return levels(pin);
}
void sim_pwm(uint8_t pin, float duty) { at(pin).mode = OUTPUT, at(pin).duty = constrain(duty, 0.0f, 1.0f); }
void analogWrite(uint8_t pin, int value) {
  spend(DIGITAL_NS);
  at(pin).mode = OUTPUT;
  if (!avr) sim_pwm(pin, (float)value / pwm_max);
  else if (value <= 0 || value == 255) set_level(pin, value > 0);
  else if (connect(pin, value)) at(pin).duty = -1;
  else set_level(pin, value >= 128);        // a pin with no PWM
}
void analogWriteResolution(int bits) { pwm_max = (float)((1 << bits) - 1); }
void analogReadResolution(int bits) { analog_max = (float)((1 << bits) - 1); }
void analogReference(uint8_t mode) { (void)mode; }
static int analog(int pin) {
  if (at(pin).kind < SHARP && pin < 8) pin += A0;           // analogRead(0): A0
  const Pin &p = at(pin);
  float counts = 0;
  if (p.kind == SHARP) counts = p.a / ((float)p.mm / 10 + p.b) / supply_v * analog_max;
  if (p.kind == BATTERY) counts = battery_v * p.a / supply_v * analog_max;
  if (p.kind == BUTTON) counts = levels(pin) ? analog_max : 0;
  if (p.kind == REFLECTIVE) {
    const float mm = (float)max(ir_mm[p.sensor], 1);
    const bool lit = p.emitter < 0 || driven(p.emitter) > 0;
    counts = 0.01f * analog_max + (lit && mm < HAL_IR_FAR_MM ? p.a * 10000 / (mm * mm) : 0);
  }
  return (int)constrain(counts, 0.0f, analog_max);
}
static uint64_t convert_ns(void) { return 13 * (1ull << max(regs[SIM_ADCSRA] & 7, 1)) * 125 / 2; }  // 104 us: at 128
int analogRead(uint8_t pin) {
  spend(ANALOG_NS + convert_ns());
  return analog(pin);
}
unsigned long pulseIn(uint8_t pin, uint8_t level, unsigned long timeout_us) {
  const Pin &p = at(pin);
  if (p.kind != ECHO || !level) {
    spend(timeout_us * 1000ull);
    return 0;
  }
  const unsigned long us = (unsigned long)((float)ir_mm[p.sensor] * 2 / 0.343f);
  spend((450 + us) * 1000ull);      // its burst, then its echo
  return us;
}
static uint8_t ledc_pin[PINS], ledc_bits[PINS];
double ledcSetup(uint8_t channel, double hz, uint8_t bits) { return ledc_bits[channel % PINS] = bits, hz; }
void ledcAttachPin(uint8_t pin, uint8_t channel) { ledc_pin[channel % PINS] = pin; }
bool ledcAttach(uint8_t pin, uint32_t, uint8_t bits) { return ledcSetup(pin, 0, bits), ledcAttachPin(pin, pin), true; }
void ledcWrite(uint8_t c, uint32_t duty) {
  sim_pwm(ledc_pin[c % PINS], (float)duty / (float)((1u << ledc_bits[c % PINS]) - 1));
}

static uint32_t seed = 1;
void randomSeed(unsigned long s) { seed = s ? (uint32_t)s : 1; }
long random(long limit) {
  seed = (uint32_t)(seed * 48271ull % 2147483647);
  return limit > 0 ? (long)(seed % (uint32_t)limit) : 0;
}
long random(long low, long high) { return low + random(high - low); }

// ---- Registers ----------------------------------------------------------------------------------------------------
static int port_pin(int port, int bit) {        // PORTB D8-13, PORTC A0-A5, PORTD D0-7
  static const int first[3] = {8, A0, 0}, bits[3] = {6, 6, 8};
  return bit < bits[port] ? first[port] + bit : -1;
}
uint16_t sim_reg_read(int reg) {
  spend(REGISTER_NS);
  if (reg <= SIM_DDRD) {
    uint16_t v = 0;
    for (int bit = 0; bit < 8; bit++) {
      const int pin = port_pin(reg % 3, bit);
      if (pin < 0) continue;
      const Pin &p = at(pin);
      v |= (reg < SIM_PINB ? p.level : reg < SIM_DDRB ? levels(pin) : p.mode == OUTPUT) << bit;
    }
    return v;
  }
  for (Timer &t : timers)
    if (reg == t.count) return timer_count(t);
  if (reg == SIM_SREG) return interrupts_on << SREG_I;
  if (reg == SIM_ADCL) return regs[SIM_ADC] & 0xFF;
  if (reg == SIM_ADCH) return regs[SIM_ADMUX] & _BV(ADLAR) ? regs[SIM_ADC] >> 2 : regs[SIM_ADC] >> 8;
  return regs[reg];
}
void sim_reg_write(int reg, uint16_t v) {
  spend(REGISTER_NS);
  if (reg <= SIM_DDRD) {
    for (int bit = 0; bit < 8; bit++) {
      const int pin = port_pin(reg % 3, bit), on = v >> bit & 1;
      if (pin < 0) continue;
      Pin &p = at(pin);
      if (reg < SIM_PINB) {
        p.level = (uint8_t)on;
        if (p.mode != OUTPUT) p.mode = on ? INPUT_PULLUP : INPUT;
      } else if (reg < SIM_DDRB) {
        if (on) p.level = !p.level;             // a one written to PINx toggles its pin
      } else if (on) {
        p.mode = OUTPUT;
      } else if (p.mode == OUTPUT) {
        p.mode = INPUT;
      }
    }
    return;
  }
  for (Timer &t : timers) {
    if (reg == t.count) return timer_set(t, v);
    if (reg == t.a || reg == t.b || reg == t.ocr[0] || (reg == SIM_ICR1 && &t == &timers[1])) {
      const uint32_t count = timer_count(t);        // its count goes on from where it was
      const uint64_t clock = clock_now();
      regs[reg] = v;
      if (&t == &timers[0]) clock_ns = clock, clock_from = now_ns;
      return timer_set(t, count < period(mode_of(t)) ? count : 0);
    }
    if (reg == t.mask && !(regs[t.mask] & 7)) timer_set(t, timer_count(t));     // its wraps till now: none was told
  }
  if (reg == SIM_SREG) return v >> SREG_I & 1 ? sim_sei() : sim_cli();
  regs[reg] = v;
  if (reg == SIM_ADCSRA && (v & _BV(ADSC))) {           // a conversion, over when it is looked at
    spend(convert_ns());
    regs[SIM_ADC] = (uint16_t)analog(A0 + (regs[SIM_ADMUX] & 7));
    regs[SIM_ADCSRA] = v & ~_BV(ADSC);
    if (v & _BV(ADIE)) pending[IRQ_ADC_vect] = true;
  }
}

// ---- Serial and I2C -------------------------------------------------------------------------------------------------
HardwareSerial Serial, Serial1, Serial2;        // the robot's one serial port, all of them
static uint64_t char_ns = 1041667, tx_free;     // at 9600 baud
void HardwareSerial::begin(unsigned long baud, ...) { char_ns = 10000000000ull / max(baud, 300ul); }
size_t HardwareSerial::write(uint8_t c) {
  if (!in_isr && tx_free > now_ns + 64 * char_ns) spend(tx_free - 64 * char_ns - now_ns);  // its buffer full
  tx_free = max(tx_free, now_ns) + char_ns;
  putchar(c);
  return 1;
}
void HardwareSerial::flush(void) {
  if (tx_free > now_ns) spend(tx_free - now_ns);
}
int HardwareSerial::available(void) {
  spend(CLOCK_READ_NS);
  return (int)rx_len;
}
int HardwareSerial::peek(void) { return rx_len ? (uint8_t)rx[rx_head] : -1; }
int HardwareSerial::read(void) {
  const int c = peek();
  if (c >= 0) rx_head = (rx_head + 1) % sizeof(rx), rx_len--;
  return c;
}

TwoWire Wire;
static uint8_t imu_regs[128] = {}, imu_at;
static void imu_measure(void) {
  auto put = [](int reg, float v) {
    const int16_t n = (int16_t)constrain(v, -32768.0f, 32767.0f);
    imu_regs[reg] = (uint8_t)(n >> 8), imu_regs[reg + 1] = (uint8_t)n;
  };
  put(0x3F, (float)(16384 >> (imu_regs[0x1C] >> 3 & 3)));                       // 1 g up
  put(0x47, gyro_dps * 32768.0f / (float)(250 << (imu_regs[0x1B] >> 3 & 3)));    // its turn rate about z, + to the left
  imu_regs[0x75] = 0x68;
  imu_regs[0x3A] = 1;                                                            // data ready
}
uint8_t TwoWire::endTransmission(uint8_t) {
  spend((n + 1) * byte_ns);
  if (!imu || (to != 0x68 && to != 0x69)) return 2;         // no answer
  if (n) imu_at = out[0] & 127;
  for (size_t i = 1; i < n; i++) imu_regs[imu_at++ & 127] = out[i];
  imu_regs[0x6B] &= 0x7F;                                   // its reset is over
  return 0;
}
uint8_t TwoWire::requestFrom(uint8_t address, size_t count, uint8_t) {
  in_i = in_n = 0;
  spend((count + 1) * byte_ns);
  if (!imu || (address != 0x68 && address != 0x69)) return 0;
  imu_measure();
  for (; in_n < count && in_n < sizeof(in); in_n++) in[in_n] = imu_regs[imu_at++ & 127];
  return (uint8_t)in_n;
}
