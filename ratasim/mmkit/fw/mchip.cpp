// The MMkit's Arduino Leonardo (ATmega32U4 at 16 MHz) simulated under the Arduino core (arduino/): the PORTed
// firmware's setup() and loop() in a coroutine, its interrupts called as the chip calls them, and the peripherals its
// code drives through their registers. UKMARSBOT's simulated ATmega328P (ratasim/ukmarsbot/fw/uchip.cpp) with the
// 32U4's ports and timers. Python (mmkit/robot.py) drives it with the msim_* functions at the end.
//
// Time: simulated, in nanoseconds. It moves when the firmware waits (delay, delayMicroseconds, an ADC conversion,
// a pass of a loop: include/msim.h) and by what its interrupts cost on the chip; the rest of its computation takes
// none. Events happen at their times inside that: Timer1's two compare matches, Timer3's. Each sets its interrupt
// flag; with the global interrupt flag set, the interrupt runs there, in the middle of whatever the firmware was
// doing, by its priority (its vector's number: TIMER1_COMPA 17, TIMER1_COMPB 18, TIMER3_COMPA 32). An interrupt
// clears the global flag while it runs; its systick's sets it again first thing (sei()), so its steppers' nest in it.
//
// Its peripherals:
//   Timer1      counting at its prescaler (TCCR1B), 16 bits: a compare match when it reaches OCR1A, OCR1B (its two
//               steppers' pulses, each interrupt moving its own compare on)
//   Timer3      the same, OCR3A: its systick, 250 Hz
//   ADC         analogRead: a conversion of 13 ADC clocks at its prescaler (ADPS), its input sampled when it
//               starts: a phototransistor lit if its emitter's pin is high, else dark
//   ports       PORTB..F drive the pins (digitalWrite, digitalwritefast.h's writes); PINx read them, its button
//               and its selector as the simulator sets them. A rising edge on STEP (D9 right, D11 left) is a step of
//               its motor, its direction its DIR pin's (D8, D10), at its microstep mode's size (M0 D23, M1 D22;
//               an input pin floats), counted while its DRV8834s are enabled (nENABLE D12 low)
//   USART       Serial1 at 57600 baud: what it prints, buffered for the simulator at that rate (its 64-byte buffer
//               full, write waits, as on the chip); what the simulator types, read back
#include <ucontext.h>

#include "Arduino.h"
#include "util/atomic.h"

void setup(void);
void loop(void);
extern "C" void TIMER1_COMPA_vect(void);
extern "C" void TIMER1_COMPB_vect(void);
extern "C" void TIMER3_COMPA_vect(void);

// ---- What the chip's work costs (ns), at 16 MHz -----------------------------------------------------------------
#define LOOP_PASS_NS 2000          // loop() returning to main() and called again
#define PASS_NS 250                // a pass of a loop (msim.h): a few instructions
#define CLOCK_READ_NS 1000         // millis(), micros()
#define REG_READ_NS 250
#define MOTOR_ISR_NS 12000         // a stepper's interrupt (its speed's table look-up, its pulse, its counters)
#define SYSTICK_ISR_NS 150000      // its systick's own work besides its sensors' conversions and waits (its
                                   // navigator, its steering, its button's debounce)
#define CHAR_NS 173611             // a character at 57600 baud
#define TX_BUFFER 64
#define CPU_HZ 16000000ull
#define STACK_BYTES (1024 * 1024)
#define NEVER (~0ull)
enum { MSIM_RUNNING = 0, MSIM_HALTED = 2 };

// ---- The coroutine and the clock --------------------------------------------------------------------------------
static ucontext_t sim_ctx, fw_ctx;
static char *fw_stack;
static uint8_t in_fw, state, sreg_i, isr_depth;
static uint64_t now_ns, until_ns;
static uint8_t regs[SIM_REGS];
static uint16_t regs16[SIM_REGS16];
SimReg8 sim_regs[SIM_REGS];
SimWord sim_regs16[SIM_REGS16];
SimAdc16 sim_adc16;

static void events(void);
static void dispatch(void);
static uint64_t next_event(void);

static void yield_if_due(void) {
  if (in_fw && now_ns >= until_ns) swapcontext(&fw_ctx, &sim_ctx);
}
static void advance(uint64_t ns) {
  uint64_t remaining = ns;
  for (;;) {
    const uint64_t t = next_event();
    // the simulator's turn (msim_run_until) comes where it falls, as an interrupt would: its physics and its
    // chip's clock keep together, however long the chip's waits
    if (in_fw && until_ns > now_ns && until_ns < t && until_ns <= now_ns + remaining) {
      remaining -= until_ns - now_ns;
      now_ns = until_ns;
      yield_if_due();
      continue;
    }
    if (t > now_ns + remaining) {
      now_ns += remaining;
      remaining = 0;
      yield_if_due();
      if (next_event() > now_ns) return;
      continue;
    }
    if (t > now_ns) {
      remaining -= t - now_ns;
      now_ns = t;
    }
    events();
    dispatch();
    yield_if_due();
  }
}
static void wait_until(uint64_t t) {
  while (now_ns < t) advance(t - now_ns);
}
void msim_pass(void) { advance(PASS_NS); }
static void fw_entry(void) {
  in_fw = 1;
  setup();
  for (;;) {
    loop();
    advance(LOOP_PASS_NS);
  }
}

unsigned long millis(void) {
  advance(CLOCK_READ_NS);
  return (uint32_t)(now_ns / 1000000u);
}
unsigned long micros(void) {
  advance(CLOCK_READ_NS);
  return (uint32_t)(now_ns / 1000u);
}
void delay(unsigned long ms) { wait_until(now_ns + (uint64_t)ms * 1000000u); }
void delayMicroseconds(unsigned int us) { wait_until(now_ns + (uint64_t)us * 1000u); }
void yield(void) { advance(LOOP_PASS_NS); }

// ---- Timers 1 and 3: 16-bit counters, their compare matches ------------------------------------------------------
enum { CMP_1A, CMP_1B, CMP_3A, NCMP };      // in their vectors' order
static uint64_t tim_base[2];                // when each timer's count was 0 (ns): Timer1, Timer3
static uint64_t cmp_next[NCMP] = {NEVER, NEVER, NEVER};
static uint8_t cmp_flag[NCMP];

static uint64_t tick_ns(int timer) {        // ns a count at its prescaler (0: stopped)
  static const uint16_t presc[8] = {0, 1, 8, 64, 256, 1024, 0, 0};
  const uint16_t p = presc[regs[timer ? SIM_TCCR3B : SIM_TCCR1B] & 7];
  return p * 1000000000ull / CPU_HZ;
}
static uint16_t count_now(int timer) {
  const uint64_t t = tick_ns(timer);
  return t ? (uint16_t)((now_ns - tim_base[timer]) / t) : regs16[timer ? SIM_TCNT3 : SIM_TCNT1];
}
static void cmp_schedule(int c) {
  const int timer = c == CMP_3A;
  const uint64_t t = tick_ns(timer);
  if (!t) {
    cmp_next[c] = NEVER;
    return;
  }
  const uint64_t ticks = (now_ns - tim_base[timer]) / t;
  const uint16_t ocr = regs16[c == CMP_1A ? SIM_OCR1A : c == CMP_1B ? SIM_OCR1B : SIM_OCR3A];
  uint16_t k = (uint16_t)(ocr - (uint16_t)ticks);
  const uint64_t ahead = k ? k : 65536u;
  cmp_next[c] = tim_base[timer] + (ticks + ahead) * t;
}
static void timer_restart(int timer, uint16_t count) {
  const uint64_t t = tick_ns(timer);
  tim_base[timer] = t ? now_ns - (uint64_t)count * t : now_ns;
  for (int c = 0; c < NCMP; c++)
    if ((c == CMP_3A) == (timer == 1)) cmp_schedule(c);
}

// ---- Interrupts -------------------------------------------------------------------------------------------------
void sim_sei(void) {
  sreg_i = 1;
  dispatch();
}
void sim_cli(void) { sreg_i = 0; }
SimAtomic::SimAtomic() {
  advance(PASS_NS);
  saved = sreg_i;
  sreg_i = 0;
}
SimAtomic::~SimAtomic() {
  sreg_i = saved;
  if (sreg_i) dispatch();
}

static void run_isr(void (*isr)(void), uint64_t cost) {
  const uint8_t saved = sreg_i;
  sreg_i = 0;
  isr_depth++;
  isr();
  advance(cost);
  isr_depth--;
  sreg_i = saved;     // RETI
}
static void dispatch(void) {
  while (sreg_i) {
    if (cmp_flag[CMP_1A] && (regs[SIM_TIMSK1] & _BV(OCIE1A))) {
      cmp_flag[CMP_1A] = 0;
      run_isr(TIMER1_COMPA_vect, MOTOR_ISR_NS);
    } else if (cmp_flag[CMP_1B] && (regs[SIM_TIMSK1] & _BV(OCIE1B))) {
      cmp_flag[CMP_1B] = 0;
      run_isr(TIMER1_COMPB_vect, MOTOR_ISR_NS);
    } else if (cmp_flag[CMP_3A] && (regs[SIM_TIMSK3] & _BV(OCIE3A))) {
      cmp_flag[CMP_3A] = 0;
      run_isr(TIMER3_COMPA_vect, SYSTICK_ISR_NS);
    } else {
      return;
    }
  }
}

// ---- Pins: the Leonardo's (digitalwritefast.h's map) --------------------------------------------------------------
#define PINS 24
static const int8_t PIN_PORT[PINS] = {SIM_PORTD, SIM_PORTD, SIM_PORTD, SIM_PORTD, SIM_PORTD, SIM_PORTC, SIM_PORTD,
                                      SIM_PORTE, SIM_PORTB, SIM_PORTB, SIM_PORTB, SIM_PORTB, SIM_PORTD, SIM_PORTC,
                                      SIM_PORTB, SIM_PORTB, SIM_PORTB, SIM_PORTB, SIM_PORTF, SIM_PORTF, SIM_PORTF,
                                      SIM_PORTF, SIM_PORTF, SIM_PORTF};
static const uint8_t PIN_BIT[PINS] = {2, 3, 1, 0, 4, 6, 7, 6, 4, 5, 6, 7, 6, 7, 3, 1, 2, 0, 7, 6, 5, 4, 1, 0};
static uint8_t input_level[PINS];           // what the simulator puts on its input pins (its button, its selector)
enum { STEPR = 9, DIRR = 8, STEPL = 11, DIRL = 10, NENABLE = 12, M1 = 22, M0 = 23 };
static int64_t steps[2];                    // each motor's position: 1/32 of a full step a unit, forward +

static uint8_t level(uint8_t pin) {
  if (pin >= PINS) return 0;
  const int p = PIN_PORT[pin], b = PIN_BIT[pin];
  if (!((regs[p + (SIM_DDRB - SIM_PORTB)] >> b) & 1)) return input_level[pin];      // an input
  return (regs[p] >> b) & 1;
}
static int microstep_units(void) {         // a step's size in 1/32 steps (motors.cpp: setMicrostepMode)
  const int m1 = level(M1);
  const int m0_in = !((regs[SIM_DDRF] >> PIN_BIT[M0]) & 1), m0 = (regs[SIM_PORTF] >> PIN_BIT[M0]) & 1;
  const int div = m0_in ? (m1 ? 32 : 4) : (m1 ? (m0 ? 16 : 8) : (m0 ? 2 : 1));
  return 32 / div;
}
static void port_written(int port, uint8_t before) {
  const uint8_t now = regs[port];
  if (port != SIM_PORTB) return;
  const int enabled = !level(NENABLE);
  const struct { int pin, dir, side, forward; } m[2] = {{STEPL, DIRL, 0, 0}, {STEPR, DIRR, 1, 1}};
  for (const auto &s : m) {
    const int b = PIN_BIT[s.pin];
    if (!((before >> b) & 1) && ((now >> b) & 1) && enabled)
      steps[s.side] += (level(s.dir) == s.forward ? 1 : -1) * microstep_units();
  }
}
void pinMode(uint8_t pin, uint8_t mode) {
  if (pin >= PINS) return;
  const int ddr = PIN_PORT[pin] + (SIM_DDRB - SIM_PORTB);
  if (mode == OUTPUT) regs[ddr] |= 1 << PIN_BIT[pin];
  else regs[ddr] &= ~(1 << PIN_BIT[pin]);
}
void digitalWrite(uint8_t pin, uint8_t val) {
  if (pin >= PINS) return;
  const int p = PIN_PORT[pin];
  const uint8_t before = regs[p];
  if (val) regs[p] |= 1 << PIN_BIT[pin];
  else regs[p] &= ~(1 << PIN_BIT[pin]);
  port_written(p, before);
}
int digitalRead(uint8_t pin) { return level(pin); }
void analogWrite(uint8_t pin, int val) {
  pinMode(pin, OUTPUT);
  digitalWrite(pin, val >= 128);
}
void attachInterrupt(uint8_t interrupt, void (*isr)(void), int mode) { (void)interrupt, (void)isr, (void)mode; }
void detachInterrupt(uint8_t interrupt) { (void)interrupt; }

// ---- ADC --------------------------------------------------------------------------------------------------------
static uint16_t analog_dark[PINS], analog_lit[PINS];
static int8_t emitter_pin[PINS];
static uint16_t adc_result;

int analogRead(uint8_t pin) {
  static const uint8_t presc[8] = {2, 2, 4, 8, 16, 32, 64, 128};
  if (pin < 18) pin += 18;                  // a channel number: A0..
  if (pin >= PINS) return 0;
  const uint16_t v = emitter_pin[pin] >= 0 && level((uint8_t)emitter_pin[pin]) ? analog_lit[pin] : analog_dark[pin];
  wait_until(now_ns + 13ull * presc[regs[SIM_ADCSRA] & 7] * 1000000000ull / CPU_HZ);
  adc_result = v;
  return v;
}
void analogReference(uint8_t mode) { regs[SIM_ADMUX] = (regs[SIM_ADMUX] & 0x3F) | (mode << 6); }
uint16_t sim_adc_read(void) { return adc_result; }

// ---- Registers --------------------------------------------------------------------------------------------------
uint8_t sim_reg_read(int reg) {
  if (reg >= SIM_PINB && reg <= SIM_PINF) {
    const int port = reg - SIM_PINB + SIM_PORTB;
    uint8_t v = 0;
    for (uint8_t pin = 0; pin < PINS; pin++)
      if (PIN_PORT[pin] == port) v |= level(pin) << PIN_BIT[pin];
    return v;
  }
  if (reg == SIM_ADCSRA && isr_depth == 0) advance(REG_READ_NS);
  if (reg == SIM_SREG) return (uint8_t)(sreg_i << SREG_I);
  return regs[reg];
}
void sim_reg_write(int reg, uint8_t value) {
  if (reg >= SIM_PINB && reg <= SIM_PINF) {     // writing PINx toggles PORTx
    const int port = reg - SIM_PINB + SIM_PORTB;
    const uint8_t before = regs[port];
    regs[port] ^= value;
    port_written(port, before);
    return;
  }
  if (reg == SIM_SREG) {
    sreg_i = (value >> SREG_I) & 1;
    if (sreg_i) dispatch();
    return;
  }
  const uint8_t before = regs[reg];
  regs[reg] = value;
  if (reg >= SIM_PORTB && reg <= SIM_PORTF) port_written(reg, before);
  if (reg == SIM_TCCR1B) timer_restart(0, count_now(0));
  if (reg == SIM_TCCR3B) timer_restart(1, count_now(1));
  if (reg == SIM_TIMSK1 || reg == SIM_TIMSK3) dispatch();
}
uint16_t sim_reg16_read(int reg) {
  if (reg == SIM_TCNT1) return count_now(0);
  if (reg == SIM_TCNT3) return count_now(1);
  return regs16[reg];
}
void sim_reg16_write(int reg, uint16_t value) {
  regs16[reg] = value;
  if (reg == SIM_TCNT1) timer_restart(0, value);
  else if (reg == SIM_TCNT3) timer_restart(1, value);
  else cmp_schedule(reg == SIM_OCR1A ? CMP_1A : reg == SIM_OCR1B ? CMP_1B : CMP_3A);
}

// ---- Events -----------------------------------------------------------------------------------------------------
static uint64_t next_event(void) {
  uint64_t t = NEVER;
  for (int c = 0; c < NCMP; c++)
    if (cmp_next[c] < t) t = cmp_next[c];
  return t;
}
static void events(void) {
  for (int c = 0; c < NCMP; c++) {
    if (cmp_next[c] > now_ns) continue;
    cmp_flag[c] = 1;
    const uint64_t t = tick_ns(c == CMP_3A);
    cmp_next[c] = t ? cmp_next[c] + 65536ull * t : NEVER;      // the same compare value: a whole turn later
  }
}

// ---- Serial -----------------------------------------------------------------------------------------------------
HardwareSerial Serial, Serial1;
static char tx[1 << 17];
static uint32_t tx_len;
static uint64_t tx_free;           // when the USART has sent all it was given
static char rx[4096];
static uint32_t rx_head, rx_len;
void HardwareSerial::begin(unsigned long baud, ...) { (void)baud; }
size_t HardwareSerial::write(uint8_t c) {
  if (this != &Serial1) return 1;
  if (tx_free > now_ns + TX_BUFFER * CHAR_NS && isr_depth == 0) wait_until(tx_free - TX_BUFFER * CHAR_NS);
  tx_free = (tx_free > now_ns ? tx_free : now_ns) + CHAR_NS;
  if (tx_len < sizeof(tx)) tx[tx_len++] = (char)c;
  return 1;
}
void HardwareSerial::flush(void) { wait_until(tx_free); }
int HardwareSerial::available(void) {
  advance(CLOCK_READ_NS);
  return this == &Serial1 ? (int)rx_len : 0;
}
int HardwareSerial::peek(void) { return this == &Serial1 && rx_len ? (uint8_t)rx[rx_head] : -1; }
int HardwareSerial::read(void) {
  if (this != &Serial1 || !rx_len) return -1;
  const int c = (uint8_t)rx[rx_head];
  rx_head = (rx_head + 1) % sizeof(rx), rx_len--;
  return c;
}
static size_t print_number(Print &p, unsigned long v, int base, bool negative) {
  char b[72], *s = b + sizeof(b) - 1;
  *s = 0;
  if (base < 2) base = 10;
  do {
    const int d = (int)(v % base);
    *--s = (char)(d < 10 ? '0' + d : 'A' + d - 10);
    v /= base;
  } while (v);
  if (negative) *--s = '-';
  return p.write(s);
}
size_t Print::print(long v, int base) {
  if (base == 10 && v < 0) return print_number(*this, (unsigned long)(-v), 10, true);
  if (base != 10) v = (long)(uint32_t)v;
  return print_number(*this, (unsigned long)v, base, false);
}
size_t Print::print(unsigned long v, int base) { return print_number(*this, v, base, false); }
size_t Print::print(double v, int digits) {
  if (isnan(v)) return write("nan");
  if (isinf(v)) return write("inf");
  if (v > 4294967040.0 || v < -4294967040.0) return write("ovf");
  char b[64];
  snprintf(b, sizeof(b), "%.*f", digits, v);
  return write(b);
}

// ---- Simulator API ----------------------------------------------------------------------------------------------
extern "C" {
int msim_boot(void) {
  for (int i = 0; i < SIM_REGS; i++) sim_regs[i].id = i;
  for (int i = 0; i < SIM_REGS16; i++) sim_regs16[i].id = i;
  memset(emitter_pin, -1, sizeof(emitter_pin));
  memset(input_level, 1, sizeof(input_level));
  // the Arduino core's init(): Timer1 and Timer3 for its PWM at 64, the ADC on at 128; interrupts on
  regs[SIM_TCCR1B] = _BV(CS11) | _BV(CS10);
  regs[SIM_TCCR3B] = _BV(CS11) | _BV(CS10);
  regs[SIM_ADCSRA] = _BV(ADEN) | _BV(ADPS2) | _BV(ADPS1) | _BV(ADPS0);
  timer_restart(0, 0);
  timer_restart(1, 0);
  sreg_i = 1;
  fw_stack = (char *)malloc(STACK_BYTES);
  if (!fw_stack) return 0;
  getcontext(&fw_ctx);
  fw_ctx.uc_stack.ss_sp = fw_stack;
  fw_ctx.uc_stack.ss_size = STACK_BYTES;
  fw_ctx.uc_link = NULL;
  makecontext(&fw_ctx, fw_entry, 0);
  return 1;
}
uint8_t msim_run_until(uint64_t t_ns) {
  if (state != MSIM_RUNNING) return state;
  until_ns = t_ns;
  if (now_ns < until_ns) swapcontext(&sim_ctx, &fw_ctx);
  return state;
}
uint64_t msim_time_ns(void) { return now_ns; }
// A motor's position (0 left, 1 right): in 1/32 of a full step, forward +
int64_t msim_steps(int side) { return side == 0 || side == 1 ? steps[side] : 0; }
int msim_enabled(void) { return !level(NENABLE); }
// An analog input (its pin, A0..: 18..23): its counts with its emitter's pin high, and low (emitter -1: none)
void msim_set_analog(int pin, int emitter, int lit, int dark) {
  if (pin < 0 || pin >= PINS) return;
  emitter_pin[pin] = (int8_t)emitter;
  analog_lit[pin] = (uint16_t)(lit < 0 ? 0 : lit > 1023 ? 1023 : lit);
  analog_dark[pin] = (uint16_t)(dark < 0 ? 0 : dark > 1023 ? 1023 : dark);
}
void msim_set_input(int pin, int high) {
  if (pin >= 0 && pin < PINS) input_level[pin] = high != 0;
}
int msim_pin(int pin) { return pin >= 0 && pin < PINS ? level((uint8_t)pin) : 0; }
uint32_t msim_serial_tx(char *buffer, uint32_t size) {
  const uint32_t n = tx_len < size ? tx_len : size;
  memcpy(buffer, tx, n);
  memmove(tx, tx + n, tx_len - n);
  tx_len -= n;
  return n;
}
void msim_serial_rx(const char *data, uint32_t n) {
  for (uint32_t i = 0; i < n && rx_len < sizeof(rx); i++, rx_len++) rx[(rx_head + rx_len) % sizeof(rx)] = data[i];
}
}
