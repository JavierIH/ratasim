// A firmware that solves the maze, on ratasim's minimal HAL (../hal.h). Put in the middle of the start cell and started
// by its button, it searches its way to the goal and back, again until it has seen all of the quickest way there, and
// then races: to the goal, back to the start, and again, faster.
//
//   maze.c     the walls it has seen, and the quickest way through them (a flood fill)
//   motion.c   its straights, its curves and its turns; the walls it sees
//   robot.h    its numbers: yours go there
#include <stdio.h>

#include "hal.h"
#include "maze.h"
#include "motion.h"
#include "robot.h"

#define SEARCHES 4              // there and back, at most
#define HALF (CELL_MM / 2)

static place at = {0, 0, NORTH};        // the cell it is in, or the one it is entering

static unsigned long ms(void) { return (unsigned long)hal_ms(); }

static void lost(void) {
  motion_stop();
  printf("%lu ms no way from (%d, %d)\n", ms(), at.x, at.y);
  for (;;) hal_delay_ms(1000);
}

// Standing in the middle of a cell, it turns to where it goes next.
static void face(int way) {
  const int turn = (way - at.heading) & 3;
  if (turn != AHEAD) turn_in_place(turn == LEFT ? 90.0f : turn == RIGHT ? -90.0f : 180.0f);
  at.heading = way;
}

// From there to where the next cell begins.
static void leave(int way, float speed) {
  if (way < 0) lost();
  face(way);
  straight(HALF, speed, speed);
  at = maze_move(at, way);
}

// Through what it does not know, as if there were no walls there, until it sees them: each cell it enters, it looks,
// and works out its way again.
static void search(target t) {
  maze_flood(t, true);
  leave(maze_way(at), SEARCH_SPEED);
  for (;;) {
    maze_see(at, wall_left(), wall_front(), wall_right());
    if (maze_is(t, at)) break;
    maze_flood(t, true);
    const int way = maze_way(at);
    if (way < 0) lost();
    switch ((way - at.heading) & 3) {
      case AHEAD: straight(CELL_MM, SEARCH_SPEED, SEARCH_SPEED); break;
      case LEFT: curve(1); break;
      case RIGHT: curve(-1); break;
      case BACK:
        straight(HALF, SEARCH_SPEED, 0.0f);
        leave(way, SEARCH_SPEED);
        continue;
    }
    at = maze_move(at, way);
  }
  straight(HALF, SEARCH_SPEED, 0.0f);
  printf("%lu ms at the %s (%d, %d)\n", ms(), t == GOAL ? "goal" : "start", at.x, at.y);
}

// By the walls it knows, the straights in one go.
static void race(target t, float top, float turning) {
  maze_flood(t, false);
  int way = maze_way(at);
  if (way < 0) lost();
  face(way);
  float mm = HALF;      // straight on, so far
  for (at = maze_move(at, way); !maze_is(t, at); at = maze_move(at, way)) {
    way = maze_way(at);
    if (way == at.heading) {
      mm += CELL_MM;
      continue;
    }
    if (mm > 0.0f) straight(mm, top, turning);
    curve(((way - at.heading) & 3) == LEFT ? 1 : -1);
    mm = 0.0f;
  }
  straight(mm + HALF, top, 0.0f);
  printf("%lu ms at the %s (%d, %d)\n", ms(), t == GOAL ? "goal" : "start", at.x, at.y);
}

int main(void) {
  printf("solver: press its button\n");
  while (!hal_button()) hal_delay_ms(10);
  while (hal_button()) hal_delay_ms(10);
  hal_led(1);
  hal_delay_ms(1000);
  printf("go\n");
  maze_init();
  motion_start();
  for (int i = 0; i < SEARCHES; i++) {
    maze_flood(GOAL, true);
    if (maze_known(at)) break;
    search(GOAL);
    search(START);
    face(NORTH);
  }
  float top = 0.5f * (SEARCH_SPEED + FAST_SPEED), turning = SEARCH_SPEED;       // the first, to have a time
  for (;; top = FAST_SPEED, turning = CURVE_SPEED) {
    printf("%lu ms race at %d mm/s, its curves at %d\n", ms(), (int)top, (int)turning);
    race(GOAL, top, turning);
    hal_delay_ms(500);
    race(START, SEARCH_SPEED, SEARCH_SPEED);
    face(NORTH);
    hal_delay_ms(500);
  }
}
