// ratasim's minimal HAL (hal.h) in the simulator: the firmware's main() on ratasim/chip/core.h (a coroutine that
// gives back control whenever it waits), its tick handler every simulated millisecond, and what the robot
// (starter/robot.py) sets and reads through the ssim_* functions at the end.
#include "hal.h"

#define CORE_YIELD_CALLS 8
#define CORE_MAIN main
#include "core.h"

static void (*tick_handler)(void);
static int duty[2], fan, led, button, battery_mv;
static int32_t encoder[2];
static int ir[HAL_IR_COUNT];
static float gyro;
static char rx[1024];     // sent to its serial port, not read yet
static uint32_t rx_head, rx_len;

int hal_own_clock;               // arduino/wired.cpp's: only its waits give back control
double hal_wheel_turns[2];       // its wheels' turns since it was switched on: cube/cube.cpp's encoders
static void poll(void) {
  if (!hal_own_clock) core_poll();
}

static int clamp(int v) { return v > HAL_DUTY_MAX ? HAL_DUTY_MAX : v < -HAL_DUTY_MAX ? -HAL_DUTY_MAX : v; }

uint32_t hal_ms(void) {
  poll();
  return core_tick;
}
void hal_delay_ms(uint32_t ms) {
  const uint32_t start = core_tick;
  while (core_tick - start < ms) core_yield();
}
void hal_on_tick(void (*handler)(void)) { tick_handler = handler; }
void hal_motors(int left, int right) {
  duty[HAL_LEFT] = clamp(left);
  duty[HAL_RIGHT] = clamp(right);
}
int32_t hal_encoder(int side) {
  poll();
  return side == HAL_LEFT || side == HAL_RIGHT ? encoder[side] : 0;
}
int hal_ir_mm(int sensor) {
  poll();
  return sensor >= 0 && sensor < HAL_IR_COUNT ? ir[sensor] : HAL_IR_FAR_MM;
}
float hal_gyro_dps(void) {
  poll();
  return gyro;
}
int hal_battery_mv(void) { return battery_mv; }
void hal_fan(int d) { fan = d < 0 ? 0 : clamp(d); }
int hal_getchar(void) {
  poll();
  if (!rx_len) return -1;
  const int c = (uint8_t)rx[rx_head];
  rx_head = (rx_head + 1) % sizeof(rx), rx_len--;
  return c;
}
int hal_button(void) {
  poll();
  return button;
}
void hal_led(int on) { led = on != 0; }
int hal_printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  int n = core_vprintf(fmt, ap);
  va_end(ap);
  return n;
}

// What it prints and reads with the C library is its serial port's too (the Makefile's --wrap).
int __real_putc(int c, FILE *f);
int __wrap_vprintf(const char *fmt, va_list ap) { return core_vprintf(fmt, ap); }
int __wrap_printf(const char *fmt, ...) {
  va_list ap;
  va_start(ap, fmt);
  int n = core_vprintf(fmt, ap);
  va_end(ap);
  return n;
}
int __wrap_putchar(int c) {
  core_tx_put((char)c);
  return c;
}
int __wrap_putc(int c, FILE *f) { return f == stdout ? __wrap_putchar(c) : __real_putc(c, f); }
int __wrap_puts(const char *s) { return hal_printf("%s\n", s); }
int __wrap_getchar(void) { return hal_getchar(); }

// ---- Simulator API ----
int ssim_ir_count(void) { return HAL_IR_COUNT; }
int ssim_boot(void) {
  for (int i = 0; i < HAL_IR_COUNT; i++) ir[i] = HAL_IR_FAR_MM;
  return core_boot();
}
uint8_t ssim_step(void) {       // one millisecond: its tick handler, then main() until it waits
  if (core_state != CORE_RUNNING) return core_state;
  core_tick++;
  if (tick_handler) core_isr(tick_handler);
  return core_resume();
}
uint32_t ssim_time_ms(void) { return core_tick; }
void ssim_set_inputs(int32_t left, int32_t right, float gyro_dps) {
  encoder[HAL_LEFT] = left, encoder[HAL_RIGHT] = right;
  gyro = gyro_dps;
}
void ssim_set_wheels(double left, double right) {
  hal_wheel_turns[HAL_LEFT] = left, hal_wheel_turns[HAL_RIGHT] = right;
}
void ssim_set_ir(int sensor, int mm) { ir[sensor] = mm; }
void ssim_set_battery(int mv) { battery_mv = mv; }
void ssim_uart_rx(const char *data, uint32_t n) {
  for (uint32_t i = 0; i < n && rx_len < sizeof(rx); i++, rx_len++) rx[(rx_head + rx_len) % sizeof(rx)] = data[i];
}
int ssim_fan(void) { return fan; }
void ssim_set_button(int pressed) { button = pressed != 0; }
int ssim_motor(int side) { return side == HAL_LEFT || side == HAL_RIGHT ? duty[side] : 0; }
int ssim_led(void) { return led; }
uint32_t ssim_uart_tx(char *buffer, uint32_t size) { return core_tx_take(buffer, size); }
