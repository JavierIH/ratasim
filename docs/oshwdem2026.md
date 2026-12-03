# The OSHWDEM 2026 maze: who reaches the goal

Every robot in ratasim, each of its modes, in the OSHWDEM 2026 maze (`ratasim ROBOT --maze oshwdem2026`, as its
makers start it, its default seed), measured on 2026-12-03 (main at 4041772). For each robot that reaches the goal,
its best mode: the fastest run that reaches it. Sorted by that run's time.

The time is the stopwatch's (`ratasim/stopwatch.py`): from the robot leaving the start cell to it entering a goal
cell, as a contest's timer takes it. A speed run's time is that run's alone, after its own search (its search's time
is given apart). No robot here is given the maze beforehand (`--known` runs are left out). Wall touches are the
simulator's contacts with walls and posts during that run (a robot resting against its start cell's back wall
between runs is not one).

| # | Robot | Best mode | Time | Its search | That run |
|---:|---|---|---:|---:|---|
| 1 | KOGUMA-CHAN Mk3 | mode 0 No.9: its search with its fan, then its fastest run | **6.52 s** | 49.7 s | grazes a post (10, 9) by the goal |
| 2 | ZoroBot3 | its exploration, then its speed run at speed 1 (`--run --speed 1`) | **7.81 s** | 73.8 s | clean (its exploration grazes 15 walls) |
| 3 | Fujin | its medium search, then its medium speed run with diagonals | **8.97 s** | 66.6 s | clean (its search grazes one wall) |
| 4 | Ratatron | its search, then race 2.6 RACE | **25.13 s** | 122.5 s | clean |
| 5 | KERISE v1 | its search, then its two runs more (its third run) | **34.56 s** | 84.3 s | clean |
| 6 | Bulebule | its exploration | **71.15 s** | 71.1 s | clean |
| 7 | NezumiBot | its wall following, the left wall (`--hand left`) | **110.15 s** | | grazes 2 posts |
| 8 | UKMARSBOT | function 2: its search | **125.26 s** | 125.3 s | grazes 2 walls |
| 9 | Perenquén | its wall following, the left wall (`--side left`) | **156.4 s** ¹ | | grazes walls and posts 11 times |
| 10 | MMkit | its search (selector SEL1 high) | **258.45 s** | 258.5 s | clean |

¹ It goes back through its start cell twice on the way, and the stopwatch starts again each time (its third run
reaches the goal in 75.0 s): 156.4 s is from its first start.

## Each robot's modes

| Robot | Mode | At the goal |
|---|---|---|
| KOGUMA-CHAN Mk3 | No.1, 2, 3 (its slalom search, 500 mm/s, no fan) | 86.6 s |
| | No.4, 5, 6, 7, 11 (its search with its fan, 1000 mm/s) | 47.9 to 50.0 s |
| | No.8 (its slalom search, then its fastest run) | its search 86.6 s; its fastest run does not reach it |
| | No.9, 10, 12 (its search with its fan, then its fastest run) | 6.52 s, 6.53 s, 6.57 s (its searches 47.9 to 49.7 s); a post grazed |
| ZoroBot3 | its exploration, then its speed run at speed 1 | 7.81 s (its exploration 73.8 s) |
| | the same at speeds 2, 3, 4, 5 | its exploration only: its speed runs hit walls |
| Fujin | its search: slow / medium / fast | 104.9 s / 66.6 s / hits a wall at 20 s |
| | its medium search, then its speed run: slow (diagonals, smooth) | 21.24 s, 21.74 s |
| | medium (diagonals, smooth) | 8.97 s, 9.36 s |
| | fast, super (diagonals, smooth) | do not reach it |
| Ratatron | its search | 122.5 s |
| | then race 2.1 LEFT FOLLOWER / 2.2 RIGHT FOLLOWER | 133.3 s / does not reach it |
| | race 2.3 NO CURVES / 2.4 SAFE RACE / 2.5 MID RACE / 2.6 RACE | 45.64 s / 32.77 s / 26.99 s / 25.13 s |
| KERISE v1 | its search, then two runs more | 84.3 s, 41.37 s, 34.56 s |
| Bulebule | its exploration | 71.15 s |
| | its run on the path it saved (`--run`) | does not reach it: a post at (10, 1) |
| NezumiBot | its wall following, left / right | 110.15 s / 157.0 s (its second run, after 16 touches) |
| UKMARSBOT | function 2, its search / function 3, its left wall follower | 125.26 s / 137.9 s ² |
| Perenquén | its wall following, left / right | 156.4 s / does not reach it in 300 s |
| MMkit | its search, then its run with turns on the spot and its smooth run | its search 258.45 s; its runs lose themselves (their firmware does not steer by the walls) |
| Ocelli | mode 3, 4, 5 (its search to (7, 7) at 0.7, 1.0, 1.2 m/s) | do not reach it: a post or a wall within 15 to 19 s |
| | mode 1, 2 (its searches to its test goals, (2, 5) and (0, 5)) | not the maze's goal |
| Gamusino, Futura, Miniskybot | their sketches: moves and demos, no maze solving | |

² Measured before UKMARSBOT's chip clock was fixed (4041772); its search's time is after it (125.22 s before).

How these were run: `ratasim ROBOT --headless --maze oshwdem2026` with each mode's options, up to 300 to 700
simulated seconds each; Ratatron's races and Bulebule's run on the flash its search left.
