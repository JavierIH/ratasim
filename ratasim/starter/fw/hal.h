// ratasim's minimal HAL: what a micromouse's firmware needs of its robot, in a few functions. Write your firmware
// against it, implement it once on your robot's chip (its timers, PWM, ADC, gyro), and the same firmware runs in the
// simulator, where ratasim implements it (hal_sim.c, on ratasim/chip/core.h):
//
//   ratasim starter --fw ~/src/mybot/firmware      # its .c and .cpp files with this hal.h, in the simulated robot
//
// The simulated robot is made from the numbers in ../config.py, NezumiBot's until they are yours: N20 motors on a 2S
// LiPo, 30 mm tyres 70.4 mm apart, 78.37 um of travel per encoder tick, 128 g, and four ideal distance sensors:
//
//   sensor      where (mm from the axle's centre: x right, y forward)   looks
//   HAL_FL      (-27.5, 29.1)                                           forward
//   HAL_SL      (-15.2, 37.3)                                           left, 15 deg forward
//   HAL_SR      ( 15.2, 37.3)                                           right, 15 deg forward
//   HAL_FR      ( 27.5, 29.1)                                           forward
//
// In a cell's centre, facing along it: a side wall reads about 71 mm, the front wall about 55 mm.
//
// Time: hal_ms() counts milliseconds; the tick handler (hal_on_tick) runs every one of them, as an interrupt. In the
// simulator main() runs until it waits (hal_delay_ms, or a loop that polls hal_ms() or a sensor): computation takes
// no simulated time, so a loop that waits for a variable its tick handler changes must call one of these functions
// (hal_delay_ms(1)): with none, the run ends and says where it was, as it does for a crash.
#ifndef RATASIM_HAL_H
#define RATASIM_HAL_H
#include <stdint.h>

enum { HAL_LEFT = 0, HAL_RIGHT = 1 };
enum { HAL_FL = 0, HAL_SL = 1, HAL_SR = 2, HAL_FR = 3, HAL_IR_COUNT };    // as config.py's IR_SENSORS
#define HAL_IR_FAR_MM 300       // nothing in the beam (or farther): this
#define HAL_DUTY_MAX 1000

#ifdef __cplusplus
extern "C" {
#endif

uint32_t hal_ms(void);                          // milliseconds since it was switched on
void hal_delay_ms(uint32_t ms);                 // waits ms milliseconds
void hal_on_tick(void (*handler)(void));        // handler called every millisecond (an interrupt: keep it short)

void hal_motors(int left, int right);           // each motor's duty, -HAL_DUTY_MAX..HAL_DUTY_MAX, forward positive
int32_t hal_encoder(int side);                  // HAL_LEFT or HAL_RIGHT: ticks since it was switched on, forward +
int hal_ir_mm(int sensor);                      // HAL_FL ...: the distance to a wall along its beam, mm
float hal_gyro_dps(void);                       // its turn rate, deg/s, positive to the left
int hal_battery_mv(void);                       // its battery's voltage, mV
void hal_fan(int duty);                         // its fan's, 0..HAL_DUTY_MAX (its downforce: ../config.py; none, no fan)
int hal_button(void);                           // 1 while its button is pressed
void hal_led(int on);
int hal_printf(const char *fmt, ...);           // its serial port (printf is this one in the simulator)
int hal_getchar(void);                          // the next character sent to it there, or -1 (getchar() too; --console: the
                                                // lines you type, each with its '\n')
#ifdef __cplusplus
}
#endif
#endif
