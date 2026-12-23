// The robot's numbers, the simulated one's: measure yours and put them here.
#ifndef ROBOT_H
#define ROBOT_H

#define CELL_MM 180.0f          // the maze's
#define MM_PER_TICK 0.07837f    // its encoders: how far a wheel rolls in a tick

// What its distance sensors read, mm: put it in the middle of a cell with walls around it.
#define SIDE_MM 71.0f           // the side walls
#define FRONT_MM 55.0f          // the front wall
// Where a side sensor's beam meets the wall, ahead of the axle: how soon it sees that the wall ends.
#define SIDE_AHEAD_MM 56.0f

// Its motors, in duty (of HAL_DUTY_MAX) with BATTERY_MV: what it takes to hold a speed, to speed up, to start moving.
#define BATTERY_MV 7400.0f
#define DUTY_PER_MM_S 0.74f
#define DUTY_PER_MM_S2 0.023f
#define DUTY_FRICTION 85.0f
#define DUTY_PER_DPS 0.455f     // turning: DUTY_PER_MM_S x half its track (35.2 mm) x pi / 180

// How hard it corrects: duty per mm behind, per degree off, per deg/s off.
#define KP_MM 12.0f
#define KP_DEG 14.0f
#define KD_DEG 0.45f
// How it centres itself: it heads this many degrees towards the middle for each mm off it.
#define CENTRE_DEG_PER_MM 0.35f
// And how much it takes its gyro to have drifted, each second, for each mm.
#define DRIFT_DEG_PER_MM_S 0.3f

// Its curves, 90 degrees from the middle of a cell's side to the middle of the next: their tightest radius, and the
// length over which they tighten to it (and open again).
#define CURVE_RADIUS_MM 65.0f
#define CURVE_EASE_MM 30.0f

// How fast: mm/s, mm/s2, deg/s, deg/s2.
#define SEARCH_SPEED 500.0f
#define FAST_SPEED 1200.0f
#define CURVE_SPEED 550.0f
#define ACCELERATION 3500.0f
#define SPIN_SPEED 500.0f
#define SPIN_ACCELERATION 5000.0f

#endif
