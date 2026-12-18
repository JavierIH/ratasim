// An example firmware on ratasim's minimal HAL (../hal.h): a left wall follower, cell by cell. Started by its
// button, it stops in the middle of each cell, sees its walls, turns where the left hand rule says (left if it can,
// else straight on, else right, else back) and drives on one cell, its heading held by its gyro and its distance to
// the side walls.
#include <math.h>
#include <stdio.h>

#include "hal.h"

#define CELL_MM 180.0f
#define MM_PER_TICK 0.0758f     // its encoders, as driven (10 cells): its wheels slip a little, 78.37 um by their size
#define SIDE_MM 71              // a side wall's reading in the middle of a cell
#define FRONT_MM 55             // the front wall's reading in the middle of a cell
#define WALL_SIDE_MM 110        // nearer: a side wall
#define WALL_FRONT_MM 140       // nearer: a front wall
#define CRUISE 420              // duty, of HAL_DUTY_MAX

static volatile float heading;  // deg, positive to the left: its gyro integrated every millisecond
static float target;            // the heading it holds

static void tick(void) { heading += hal_gyro_dps() * 0.001f; }

static float travelled_mm(int32_t l0, int32_t r0) {
  return 0.5f * (float)((hal_encoder(HAL_LEFT) - l0) + (hal_encoder(HAL_RIGHT) - r0)) * MM_PER_TICK;
}

static int front_mm(void) { return (hal_ir_mm(HAL_FL) + hal_ir_mm(HAL_FR)) / 2; }

// One cell ahead: its speed up and down, its heading held, centred between the side walls it sees; it stops short if
// the front wall comes first.
static void forward(float mm) {
  const int32_t l0 = hal_encoder(HAL_LEFT), r0 = hal_encoder(HAL_RIGHT);
  float d;
  while ((d = travelled_mm(l0, r0)) < mm && front_mm() > FRONT_MM) {
    float speed = CRUISE;
    if (d < 40.0f) speed = 150.0f + (CRUISE - 150.0f) * d / 40.0f;
    if (mm - d < 50.0f) speed = 120.0f + (CRUISE - 120.0f) * (mm - d) / 50.0f;
    float steer = 12.0f * (target - heading);
    const int sl = hal_ir_mm(HAL_SL), sr = hal_ir_mm(HAL_SR);
    if (sl < WALL_SIDE_MM && sr < WALL_SIDE_MM) steer += 2.0f * (float)(sl - sr);
    else if (sl < WALL_SIDE_MM) steer += 4.0f * (float)(sl - SIDE_MM);
    else if (sr < WALL_SIDE_MM) steer -= 4.0f * (float)(sr - SIDE_MM);
    hal_motors((int)(speed - steer), (int)(speed + steer));
    hal_delay_ms(1);
  }
  hal_motors(0, 0);
  hal_delay_ms(150);
}

// Its front wall at FRONT_MM: where a cell's middle is (its encoders drift, the walls do not).
static void align_front(void) {
  for (int t = 0, still = 0; t < 600 && still < 40; t++) {
    const int error = front_mm() - FRONT_MM;
    int duty = 8 * error;
    if (duty > 200) duty = 200;
    if (duty < -200) duty = -200;
    const int steer = (int)(12.0f * (target - heading));
    still = error >= -1 && error <= 1 ? still + 1 : 0;
    hal_motors(duty - steer, duty + steer);
    hal_delay_ms(1);
  }
  hal_motors(0, 0);
}

// In place, by its gyro.
static void turn(float deg) {
  target += deg;
  for (int still = 0; still < 60;) {
    const float error = target - heading;
    float duty = 18.0f * error;
    if (duty > 350.0f) duty = 350.0f;
    if (duty < -350.0f) duty = -350.0f;
    if (fabsf(duty) < 90.0f && fabsf(error) > 0.5f) duty = duty < 0 ? -90.0f : 90.0f;
    still = fabsf(error) < 1.0f && fabsf(hal_gyro_dps()) < 20.0f ? still + 1 : 0;
    hal_motors((int)-duty, (int)duty);
    hal_delay_ms(1);
  }
  hal_motors(0, 0);
  hal_delay_ms(100);
}

int main(void) {
  hal_on_tick(tick);
  printf("wall follower: press its button\n");
  while (!hal_button()) hal_delay_ms(10);
  while (hal_button()) hal_delay_ms(10);
  hal_led(1);
  hal_delay_ms(1000);
  heading = target = 0.0f;
  printf("go\n");
  for (int cells = 1;; cells++) {
    const int left = hal_ir_mm(HAL_SL) < WALL_SIDE_MM, right = hal_ir_mm(HAL_SR) < WALL_SIDE_MM;
    const int front = front_mm() < WALL_FRONT_MM;
    const char *move = !left ? "left" : !front ? "ahead" : !right ? "right" : "back";
    printf("%lu ms cell %d walls %c%c%c: %s\n", (unsigned long)hal_ms(), cells, left ? 'L' : '.', front ? 'F' : '.',
           right ? 'R' : '.', move);
    if (front) align_front();
    if (!left) turn(90.0f);
    else if (front && !right) turn(-90.0f);
    else if (front) turn(180.0f);
    forward(CELL_MM);
  }
}
