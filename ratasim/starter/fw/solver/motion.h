// How it moves: a way made of straights and curves, with no stop between them.
#ifndef MOTION_H
#define MOTION_H
#include <stdbool.h>

void motion_start(void);        // its motors on: it holds the place and the heading it has now
void motion_stop(void);
void straight(float mm, float top, float end);  // so many mm, at up to a top speed (mm/s), and the speed it ends at
void curve(int side);           // from the middle of a cell's side to the middle of the next one's: 1 left, -1 right
void turn_in_place(float deg);  // standing in the middle of a cell, positive to the left

// The walls of the cell it is entering, seen from its side.
bool wall_left(void);
bool wall_front(void);
bool wall_right(void);

#endif
