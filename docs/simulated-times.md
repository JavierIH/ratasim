# Simulated times: who reaches the goal

Every robot in ratasim, each of its modes, in the simulator, in its default maze (`ratasim ROBOT --maze oshwdem2026`,
a copy of that contest's maze layout; as its makers start it, its default seed), measured on 2026-12-04 (main at
53b5392). These are the simulator's times, not a contest's: none of these runs took place at OSHWDEM or at any other
event, and they say nothing of how the real robots did there. ZoroBot3 measured again the same day with its firmware
back at 1056343 (2026-03; with its makers' latest, 8b71701, its best was 7.81 s, at speed 1). Fujin measured again on
2026-12-06, its IR spot drawn smooth across a wall's end and its chip's clock fixed (62ac79b, bfdc397). On 2026-12-23
(3d99430) each robot's best mode was run again, or, for Ratatron, Fujin and Bulebule, its full check (`tests/robots.py
--full`): the same times, but NezumiBot's and the MMkit's, whose models had changed since (its tyres' grip, f4f9799;
its dimensions, measured on its photo, fe7beb9): theirs are the new ones. For each robot that reaches the goal, its best mode: the fastest run that reaches it. Sorted by that run's time.

The time is the stopwatch's (`ratasim/stopwatch.py`): from the robot leaving the start cell to it entering a goal
cell, as a contest's timer takes it. A speed run's time is that run's alone, after its own search (its search's time
is given apart). No robot here is given the maze beforehand (`--known` runs, below, do no better). Wall touches are
the simulator's contacts with walls and posts during that run (a robot resting against its start cell's back wall
between runs is not one).

| # | Robot | Best mode | Time | Its search | That run |
|---:|---|---|---:|---:|---|
| 1 | ZoroBot3 | its exploration, then its speed run at speed 5 (`--run`, its makers' menu) | **5.13 s** | 64.2 s | grazes a post (9, 9) by the goal (its exploration grazes 12 walls) |
| 2 | KOGUMA-CHAN Mk3 | mode 0 No.9: its search with its fan, then its fastest run (`--number 9`) | **6.52 s** | 49.7 s | grazes a post (10, 9) by the goal |
| 3 | Fujin | its medium search, then its medium speed run with diagonals (`--mode medium --run --run-speed medium --run-mode diagonals`) | **9.02 s** | 66.8 s | clean (its search grazes one wall) |
| 4 | Bulebule | its exploration, then its speed run on the path it saved (`--run`, 0.25 N, its boot's) | **15.59 s** | 73.4 s | clean (its way back touches 2 posts and stops) |
| 5 | Ratatron | its search, then race 2.6 RACE (`--race 6`) | **25.13 s** | 122.5 s | clean |
| 6 | KERISE v1 | its search, then its runs, each faster (its sixth run) | **29.16 s** ¹ | 84.3 s | grazes 3 walls (its fifth, 29.61 s, clean) |
| 7 | Perenquén | its wall following, the left wall (`--side left`) | **65.0 s** ² | | grazes 2 walls and a post |
| 8 | NezumiBot | its wall following, the left wall (`--hand left`) | **104.50 s** | | grazes 2 posts (its second time there; its first 105.44 s, 3 posts) |
| 9 | UKMARSBOT | function 2: its search | **125.26 s** | 125.3 s | grazes 2 walls |
| 10 | MMkit | its search (selector SEL1 high) | **256.82 s** | 256.8 s | grazes a wall ³ |

¹ After its search, each of its runs faster than the one before: 41.37, 34.56, 31.10, 29.61 and 29.16 s; the next
one cut by the time limit (below), at 481 s simulated.

² A wall follower: on and on along the left wall, back through its start cell (the stopwatch starts again there) and
through the goal. 65.0 s is its fifth time from its start cell to the goal, at 480 s simulated. The first time it
reaches the goal is 156.4 s after it first left its start cell (75.0 s from its third time through it), the second
85.5 s.

³ Its run after its search leaves the start cell at 387 s simulated and ends against walls at (3, 11): its firmware
does not steer by the walls in it.

⁴ Bulebule measured again on 2026-12-17: its motors as its docs name them (2026-12-05), its tyres fitted to its speed
run, its IR walls by their incidence (task 18, docs/robots.md). Its exploration at 0.40 N and up, which reached the
goal before (57.25 s at 0.40 N), hits a wall since its motors' change.

## Each robot's modes

| Robot | Mode | At the goal |
|---|---|---|
| KOGUMA-CHAN Mk3 | No.1, 2, 3 (its slalom search, 500 mm/s, no fan) | 86.6 s |
| | No.4, 5, 6, 7 (its search with its fan, 1000 mm/s) | 47.9 to 50.0 s |
| | No.8 (its slalom search, then its fastest run) | its search 86.6 s; its fastest run stopped by its fail-safe at (9, 0) |
| | No.9, 10, 12 (its search with its fan, then its fastest run) | 6.52 s, 6.53 s, 6.57 s (its searches 49.7, 48.2, 47.9 s); each grazes the post (10, 9) by the goal (No.10 also (4, 4)) |
| | No.11 (as 10, its fastest run 4 times) | its search 48.0 s; its first fastest run stopped by its fail-safe at (9, 0) |
| ZoroBot3 | its exploration, then its speed run with diagonals at speed 5 / 4 | 5.13 s / 5.57 s (its exploration 64.2 s) |
| | at speeds 1, 2, 3 | its exploration only: its speed runs end on a post, (13, 1) or (15, 4) |
| | `--known --speed 5` | 5.12 s |
| Fujin | its search: slow / medium / fast | 105.4 s / 66.8 s / hits a wall at 17 s |
| | its medium search, then its speed run: slow (smooth, diagonals, time) | 21.82 s, 21.27 s, 21.29 s |
| | medium (smooth, diagonals, time) | 9.38 s, 9.02 s, 9.02 s |
| | fast, super (smooth, diagonals, time) | do not reach it |
| | its slow search, then its speed run with diagonals: medium / fast, super | 9.02 s / do not reach it |
| | `--known`: slow, medium (smooth, diagonals, time) / fast, super | 21.83, 21.30, 21.33 s; 9.38, 9.01, 9.02 s / do not reach it |
| Ratatron | its search | 122.5 s |
| | then race 2.1 LEFT FOLLOWER / 2.2 RIGHT FOLLOWER (three times to the goal in 900 s) | 133.1 to 133.3 s / 171.8 to 172.3 s |
| | race 2.3 NO CURVES / 2.4 SAFE RACE / 2.5 MID RACE / 2.6 RACE | 45.64 s / 32.77 s / 26.99 s / 25.13 s |
| KERISE v1 | its search, then its runs | 84.3 s, then 41.37, 34.56, 31.10, 29.61, 29.16 s (the last grazes 3 walls) |
| Bulebule | its exploration at 0.25 N (its boot's), 0.30, 0.35 N (`--force-steps 3` to `5`) ⁴ | 73.39 s, 69.25 s, 65.85 s |
| | at 0.40, 0.45, 0.50 N (`--force-steps 6` to `8`) ⁴ | do not reach it: a wall |
| | its run on the path it saved (`--run`) at 0.25 N / 0.30, 0.35 N ⁴ | 15.59 s / do not reach it: a post |
| NezumiBot | its wall following, left / right | 105.44 s, 104.50 s / 138.0 s (209.8 s from its first start); grazing |
| | `--party` (swapping hands) | does not reach it |
| UKMARSBOT | function 2, its search / function 3, its left wall follower | 125.26 s / 137.92 s (clean) |
| Perenquén | its wall following, left / right | 156.4 s, then 85.5 s, 65.0 s ² / 338.9 s from its first start (81.1 s from its last); grazing |
| | `--speed 1000 --gain 100`, `--speed 1500 --gain 200`, either side | do not reach it: against a wall |
| MMkit | its search, then its run with turns on the spot and its smooth run | its search 256.82 s ³ |
| Ocelli | mode 3, 4, 5 (its search to (7, 7) at 0.7, 1.0, 1.2 m/s) | do not reach it: a post or a wall within 15 to 19 s |
| | mode 1, 2 (its searches to its test goals, (2, 5) and (0, 5)) | not the maze's goal |
| Gamusino, Futura, Miniskybot | their sketches: moves and demos, no maze solving | |
| Ratatron II | its model only, no firmware yet | |

How these were run: `ratasim ROBOT --headless --maze oshwdem2026` with each mode's options, up to 300 to 900
simulated seconds each and 7.5 min of the computer's time (`timeout 450`), six at a time; Ratatron's races and
Bulebule's run on the flash its search left.
