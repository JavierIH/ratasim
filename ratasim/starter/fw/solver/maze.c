#include "maze.h"

#include <string.h>

// What each move takes, in hundredths of a second: what the flood adds up. A cell straight on is quicker than a turn,
// so the way it finds is the quickest, not the one with the fewest cells.
static const uint16_t COST[4] = {[AHEAD] = 18, [RIGHT] = 30, [BACK] = 150, [LEFT] = 30};
#define FAR UINT16_MAX

static uint8_t walls[SIZE][SIZE], seen[SIZE][SIZE];     // a bit for each side of a cell: 1 << NORTH ...
static uint16_t cost[SIZE][SIZE][4];    // from a cell, heading somewhere, to the target
static bool unknown_open;

place maze_move(place p, int heading) {
  static const int8_t DX[4] = {0, 1, 0, -1}, DY[4] = {1, 0, -1, 0};
  return (place){p.x + DX[heading], p.y + DY[heading], heading};
}

static bool inside(place p) { return p.x >= 0 && p.x < SIZE && p.y >= 0 && p.y < SIZE; }

static void set_wall(place p, int side, bool wall) {
  const place next = maze_move(p, side);
  const int back = (side + 2) & 3;
  if (seen[p.x][p.y] & 1 << side) return;       // the first time counts: from where it is seen best
  seen[p.x][p.y] |= 1 << side;
  if (wall) walls[p.x][p.y] |= 1 << side;
  if (!inside(next)) return;
  seen[next.x][next.y] |= 1 << back;
  if (wall) walls[next.x][next.y] |= 1 << back;
}

void maze_init(void) {
  memset(walls, 0, sizeof walls);
  memset(seen, 0, sizeof seen);
  for (int i = 0; i < SIZE; i++) {
    set_wall((place){i, 0, 0}, SOUTH, true);
    set_wall((place){i, SIZE - 1, 0}, NORTH, true);
    set_wall((place){0, i, 0}, WEST, true);
    set_wall((place){SIZE - 1, i, 0}, EAST, true);
  }
  set_wall((place){0, 0, 0}, EAST, true);       // the rules: the start cell has one way out, north
  set_wall((place){0, 0, 0}, NORTH, false);
}

void maze_see(place p, bool left, bool front, bool right) {
  set_wall(p, (p.heading + LEFT) & 3, left);
  set_wall(p, p.heading, front);
  set_wall(p, (p.heading + RIGHT) & 3, right);
}

bool maze_is(target t, place p) {
  if (t == START) return p.x == 0 && p.y == 0;
  return (p.x == SIZE / 2 - 1 || p.x == SIZE / 2) && (p.y == SIZE / 2 - 1 || p.y == SIZE / 2);  // the four in the centre
}

static bool open_side(place p, int side) {
  const uint8_t bit = 1 << side;
  return seen[p.x][p.y] & bit ? !(walls[p.x][p.y] & bit) : unknown_open;
}

// From the target outwards: each time a cell gets a better time, the ones it can be entered from are worked out again.
void maze_flood(target t, bool optimistic) {
  static place queue[SIZE * SIZE * 4];
  static bool queued[SIZE][SIZE][4];
  const int room = SIZE * SIZE * 4;
  int first = 0, count = 0;
  unknown_open = optimistic;
  memset(cost, 0xff, sizeof cost);
  for (int x = 0; x < SIZE; x++)
    for (int y = 0; y < SIZE; y++)
      for (int d = 0; d < 4; d++)
        if (maze_is(t, (place){x, y, d})) {
          cost[x][y][d] = 0;
          queue[count++] = (place){x, y, d};
          queued[x][y][d] = true;
        }
  while (count) {
    const place p = queue[first];
    first = (first + 1) % room, count--;
    queued[p.x][p.y][p.heading] = false;
    place from = maze_move(p, (p.heading + 2) & 3);     // it came in heading p.heading, so from the cell behind
    if (!inside(from) || !open_side(from, p.heading)) continue;
    for (int d = 0; d < 4; d++) {       // whatever its heading was there
      const uint32_t c = cost[p.x][p.y][p.heading] + COST[(p.heading - d) & 3];
      if (c >= cost[from.x][from.y][d]) continue;
      cost[from.x][from.y][d] = c;
      if (queued[from.x][from.y][d]) continue;
      queued[from.x][from.y][d] = true;
      from.heading = d;
      queue[(first + count++) % room] = from;
    }
  }
}

int maze_way(place p) {
  uint32_t best = FAR;
  int way = -1;
  for (int turn = 0; turn < 4; turn++) {
    const int d = (p.heading + turn) & 3;
    if (!open_side(p, d)) continue;
    const place next = maze_move(p, d);
    const uint32_t c = (uint32_t)cost[next.x][next.y][d] + COST[turn];
    if (cost[next.x][next.y][d] != FAR && c < best) best = c, way = d;
  }
  return way;
}

bool maze_known(place p) {
  while (cost[p.x][p.y][p.heading]) {
    const int d = maze_way(p);
    if (d < 0 || !(seen[p.x][p.y] & 1 << d)) return false;
    p = maze_move(p, d);
  }
  return true;
}
