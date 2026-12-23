// What it knows of the maze, and the way through it.
#ifndef MAZE_H
#define MAZE_H
#include <stdbool.h>
#include <stdint.h>

#define SIZE 16
enum { NORTH, EAST, SOUTH, WEST };
enum { AHEAD, RIGHT, BACK, LEFT };      // a turn: (where it goes - where it heads) & 3

typedef struct { int8_t x, y, heading; } place; // a cell, and where the robot heads in it
typedef enum { GOAL, START } target;

void maze_init(void);                                       // the outer walls and the start cell's, all else unknown
void maze_see(place p, bool left, bool front, bool right);  // the walls it sees from there
bool maze_is(target t, place p);
// The time from every cell to a target; walls not seen yet: none there (optimistic, to search) or there (to race).
void maze_flood(target t, bool optimistic);
int maze_way(place p);          // where to go from there, by the last flood: NORTH ..., or -1: no way
bool maze_known(place p);       // all the way from there, by the last flood, goes between walls it has seen
place maze_move(place p, int heading);      // the next cell that way

#endif
