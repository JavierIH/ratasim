// Every millisecond (tick) a reference moves along the leg it is on, a straight, a curve or a turn: where it should be
// by now. Its motors get the duty that takes, plus a correction for how far off its encoders and its gyro say it is.
// The walls put right what those cannot know: the side ones centre it, and where one of them ends, or how far the
// front one is, says how far along it really is.
#include "motion.h"

#include <math.h>
#include <stdlib.h>

#include "hal.h"
#include "robot.h"

#define DT 0.001f
#define DEG 57.29578f
#define HALF_WALL_MM 6.0f

enum { STILL, STRAIGHT, CURVE, TURN };
typedef struct {
  int what;
  float length;         // mm (a TURN's: deg)
  float top, end;       // speeds, mm/s
  float deg;            // how much its heading changes, positive to the left
} leg;

static leg now;                         // the one it is on
static leg next;                        // the one after it, once
static volatile bool waiting;           // this is true
static volatile float s;                // the reference: how far along the leg ...
static float speed, rate;               // ... mm/s, deg/s ...
static float heading_ref, heading_leg;  // ... its heading; the leg's when it began
static float gone, heading;             // what it measures: how far along the leg, its heading
static int32_t last_left, last_right;   // its encoders
static bool on;

static float clamp(float v, float most) { return v > most ? most : v < -most ? -most : v; }

// The next step of a speed on its way to `top` that can still get down to `end` in what is left.
static float next_speed(float v, float top, float end, float left, float acceleration) {
  const float brake = sqrtf(end * end + 2.0f * acceleration * fmaxf(left, 0.0f));
  return v + clamp(fminf(top, brake) - v, acceleration * DT);
}

// How far it is to the right of the middle, by the side walls it sees (none: 0), mm.
static float off_centre(void) {
  const float left = hal_ir_mm(HAL_SL) - SIDE_MM, right = hal_ir_mm(HAL_SR) - SIDE_MM;
  const bool l = left < 25.0f, r = right < 25.0f;
  return clamp(l && r ? 0.5f * (left - right) : l ? left : r ? -right : 0.0f, 12.0f);
}

static int with_friction(float duty) { return (int)(duty + DUTY_FRICTION * clamp(duty / 20.0f, 1.0f)); }

static void tick(void) {
  const int32_t l = hal_encoder(HAL_LEFT), r = hal_encoder(HAL_RIGHT);
  const float gyro = hal_gyro_dps();
  gone += 0.5f * (float)((l - last_left) + (r - last_right)) * MM_PER_TICK;
  heading += gyro * DT;
  last_left = l, last_right = r;
  if (!on) return;

  if (waiting && s >= now.length) {     // on to the next leg, from where this one ends
    s = now.what == TURN ? 0.0f : s - now.length;
    gone = now.what == TURN ? 0.0f : gone - now.length;
    heading_ref = heading_leg += now.deg;
    now = next;
    waiting = false;
  }
  const float before = speed, left = now.length - s;
  float steer = 0.0f;
  if (now.what == TURN) {
    rate = next_speed(fabsf(rate), SPIN_SPEED, 0.0f, left, SPIN_ACCELERATION);
    s += rate * DT;
    rate = copysignf(rate, now.deg);
  } else {
    speed = next_speed(speed, now.top, now.end, left, ACCELERATION);
    s += speed * DT;
    rate = 0.0f;
    if (now.what == CURVE) {    // it tightens, holds, and opens again
      const float tight = clamp(fminf(s, left) / CURVE_EASE_MM, 1.0f);
      rate = copysignf(fmaxf(tight, 0.0f) * speed / CURVE_RADIUS_MM * DEG, now.deg);
    } else if (now.what == STRAIGHT) {
      const float off = off_centre();
      steer = CENTRE_DEG_PER_MM * off;
      heading -= DRIFT_DEG_PER_MM_S * off * DT;         // off to the same side for long: its gyro has drifted
    }
  }
  heading_ref += rate * DT;

  const float drive = DUTY_PER_MM_S * speed + DUTY_PER_MM_S2 * (speed - before) / DT +
                      (now.what == TURN ? 0.0f : KP_MM * (s - gone));
  const float turn = DUTY_PER_DPS * rate + KP_DEG * (heading_ref + steer - heading) + KD_DEG * (rate - gyro);
  const float battery = BATTERY_MV / (float)hal_battery_mv();
  hal_motors(with_friction((drive - turn) * battery), with_friction((drive + turn) * battery));
}

void motion_start(void) {
  hal_on_tick(tick);
  hal_delay_ms(2);      // its encoders read
  now = (leg){STILL};
  s = speed = rate = gone = heading = heading_ref = heading_leg = 0.0f;
  on = true;
}

void motion_stop(void) {
  on = false;
  hal_motors(0, 0);
}

static void begin(leg l) {
  next = l;
  waiting = true;
  while (waiting) hal_delay_ms(1);
}

static bool there(void) {
  hal_delay_ms(1);
  return s >= now.length;
}

// ---- What the walls say ----
#define SEEN_MM 40.0f           // this much farther than it should be, it is not that wall
#define FRONT_ENTERING_MM (FRONT_MM + CELL_MM / 2)      // the front wall from where it enters a cell

static float front_mm(void) { return 0.5f * (hal_ir_mm(HAL_FL) + hal_ir_mm(HAL_FR)); }
bool wall_left(void) { return hal_ir_mm(HAL_SL) < SIDE_MM + SEEN_MM; }
bool wall_right(void) { return hal_ir_mm(HAL_SR) < SIDE_MM + SEEN_MM; }
bool wall_front(void) { return front_mm() < FRONT_ENTERING_MM + SEEN_MM; }

// A wall says how far ahead a cell begins, that one or any other, and its leg ends `past` where one does: the leg's
// length is put right, all of it, or a part when the wall says it again the next millisecond.
static void put_right(float ahead, float past, float part) {
  const float error = remainderf(now.length - past - gone - ahead, CELL_MM);
  if (fabsf(error) < 60.0f) now.length -= part * error;
}

// Straight on, to its end.
static void follow(float past) {
  bool left = wall_left(), right = wall_right();
  while (!there()) {
    const bool l = wall_left(), r = wall_right();
    if ((left && !l) || (right && !r)) put_right(SIDE_AHEAD_MM - HALF_WALL_MM, past, 1.0f);    // where one ends
    left = l, right = r;
    const int fl = hal_ir_mm(HAL_FL), fr = hal_ir_mm(HAL_FR);
    if (fl < 250 && fr < 250 && abs(fl - fr) < 15) put_right(0.5f * (fl + fr) - FRONT_ENTERING_MM, past, 0.05f);
  }
}

// ---- Its legs ----
void straight(float mm, float top, float end) {
  begin((leg){STRAIGHT, mm, top, end, 0.0f});
  follow(end > 0.0f ? 0.0f : CELL_MM / 2);      // it stops in the middle of a cell
}

void curve(int side) {
  const float ease = CURVE_EASE_MM, radius = CURVE_RADIUS_MM, v = now.end;
  // What is left of half a cell before the curve and after it.
  const float room = CELL_MM / 2 - (radius + ease * ease / (24.0f * radius) + ease / 2);
  begin((leg){STRAIGHT, room, v, v, 0.0f});
  follow(room);
  begin((leg){CURVE, radius * 90.0f / DEG + ease, v, v, side * 90.0f});
  while (!there()) {}
  begin((leg){STRAIGHT, room, v, v, 0.0f});
  follow(0.0f);
}

void turn_in_place(float deg) {
  hal_delay_ms(100);
  begin((leg){TURN, fabsf(deg), 0.0f, 0.0f, deg});
  while (!there()) {}
  hal_delay_ms(100);
}
