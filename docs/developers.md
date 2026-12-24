# For developers

What the README leaves out: your own firmware on a robot, the mazes, the options every robot takes, the tools that
measure and fit a run, the window, and the tests. How a run works inside and what is not modelled:
[how-it-works.md](how-it-works.md); a robot of your own: [your-robot.md](your-robot.md); each robot's modes and
what it does: [robots.md](robots.md).

## Installing

The submodules are the robots' own repositories (their firmware, PCBs and 3D models) and the mazes. Each command asks
for the ones it needs; `git submodule update --init` downloads them all but Bulebule's own two, which `ratasim doctor`
gives the command for (not `git clone --recursive`: one of Perenquén's has no address and stops it). Some robots fetch
more the first time they run, kept in their build folders: Futura's files from its maker's site, Bulebule's and
UKMARSBOT's parts from KiCad's 3D libraries (and Bulebule's PCB layout), Fujin's board, Miniskybot's SkyMega board,
Gamusino's IMU driver.
ZoroBot3's 3D model is the one file to fetch by hand, and only its looks need it (without it the robot is drawn with
simple shapes, and its run is the same): in [its Onshape
document](https://cad.onshape.com/documents/c2349433f4c043eb0ce1efdc/w/394e4193cf2128d0e3f2c628/e/d0ea661264a18ad6b8f6ed22),
export its "Full Assembly" as one STEP file to `ratasim/zorobot/cad/Full_Assembly.step`.

On macOS or Windows, or without root on Linux, a container (`Dockerfile`; Docker or Podman) runs it headless,
your clone of the repository mounted in it:

```sh
docker build -t ratasim .
docker run --rm -it -v "$PWD":/ratasim -u "$(id -u):$(id -g)" ratasim doctor
docker run --rm -it -v "$PWD":/ratasim -u "$(id -u):$(id -g)" ratasim ukmarsbot --headless --record ukmarsbot.mp4
```

## Your own firmware

Every robot builds its makers' firmware from its submodule, or, with `--fw`, from a folder you give it: a clone of
their repository with your changes, built for the simulated chip as theirs is. A change to a robot's firmware is then
tried in any maze, traced (`--trace`), and its turns measured (`ratasim turns`) before it goes onto the robot.

```sh
ratasim zorobot --fw ~/src/ZoroBot3 --maze apec2026 --run
ratasim matrix out --robots zorobot --fw makers,~/src/ZoroBot3 --seeds 0,1,2     # theirs and yours, side by side
```

`ratasim matrix --fw` runs each folder's firmware (`makers`: the submodule's) in every maze and with every seed, in
parallel, and its table puts them one under the other: whether the change is better, and not in one maze only.

`--fw` does the same as an environment variable, `ratasim ROBOT --help` says which, for the tools that take no `--fw`
(`ratasim bench`) or for a second folder:

| Robot | Variable | What is in the folder |
|---|---|---|
| Ratatron | `RATATRON_DIR` | a clone of ratatron |
| ZoroBot3 | `ZOROBOT3_DIR` | of ZoroBot3 |
| KOGUMA-CHAN Mk3 | `KOGUMA_DIR` | of KOGUMA.MkIIl |
| Fujin | `FUJIN_DIR` | of fujin |
| KERISE v1 | `KERISE_DIR` | of micromouse-kerise-v1 |
| UKMARSBOT | `MAZERUNNER_DIR` | of mazerunner-core (its boards: `UKMARSBOT_DIR`, of ukmarsbot) |
| Gamusino | `GAMUSINO_DIR` | of gamusino |
| Bulebule | `BULEBULE_DIR` | of bulebule, its submodules `src/mmlib` and `src/printf` too |
| NezumiBot | `NEZUMIBOT_DIR` | of NezumiBot |
| Perenquén | `PERENQUEN_DIR` | of perenquen (its library: `AVERSIVE_DIR`, of aversive4dspic) |
| Ocelli | `OCELLI_DIR` | of micromouse_ocelli |
| MMkit | `PORTED_DIR` | of ported-micromouse |
| Miniskybot | `MINISKYBOT_FW_DIR` | an Arduino sketch (`.ino`) for its Skymega (its 3D parts: `MINISKYBOT_DIR`) |
| Starter | `STARTER_FW_DIR` | your own `.c` and `.cpp` files, an Arduino sketch or an STM32Cube project (below) |

Each folder has a build folder of its own: going from one to the other builds nothing again. Futura takes none: its
firmware is its kit's project with its lecture's controller sample ([robots.md](robots.md#futura)).

A crash of the firmware or a loop of its that never waits ends the run, exit code 1, and says where: `firmware fault: a
bad pointer, in flood (maze.c:88), called from next_move (search.c:41), main (main.c:120)`. For a debugger, `gdb --args
python3 -m ratasim ROBOT --headless ...`: every firmware is built with its symbols (in gdb, `set breakpoint pending on`,
then `break FUNCTION`).

A firmware of your own, with no robot here to fork, runs on the starter robot. Write it against a small HAL
([ratasim/starter/fw/hal.h](../ratasim/starter/fw/hal.h): motors, encoders, four distance sensors, a gyro, a fan, the
battery's voltage, a button, a LED, a serial port, a millisecond tick), and implement that HAL once on your robot. The
same C or C++ files then run in the simulator with no simulated chip to write, in a ready-made robot, or in yours:
`ratasim new` makes you a copy of it with its numbers to change. An Arduino sketch or an STM32CubeIDE project runs there
as it is, with one file that says what is on each pin ([your-robot.md](your-robot.md#an-arduino-sketch-as-it-is)).

```sh
ratasim starter                                   # its example: a left wall follower (ratasim/starter/fw/example)
ratasim starter --fw solver                       # the other: search, way back and race (ratasim/starter/fw/solver)
ratasim starter --fw ~/src/mybot/firmware --maze stairs --expect goal   # your .c and .cpp files
ratasim starter --fw sketch                       # an Arduino sketch, its pins in a wiring.h (ratasim/starter/fw/sketch)
ratasim starter --fw cubemx                       # an STM32Cube project, its pins in a wiring.h too (.../fw/cubemx)
ratasim new ~/src/mybot                           # a robot of your own, and ratasim ~/src/mybot to run it
```

How a run works and what is not modelled: [how-it-works.md](how-it-works.md). A robot of your own, from the starter or
from any robot here (`ratasim new FOLDER --from ROBOT`): [your-robot.md](your-robot.md).

## Mazes

Every robot takes `--maze` with a file in the micromouseonline text format or a name: the five of `ratasim/mazes`
(`oshwdem2026`, the practice and test mazes) or one of the 525 classic 16x16 competition mazes (APEC, All Japan,
the UK and many more) of [micromouseonline/mazefiles](https://github.com/micromouseonline/mazefiles), the collection
that [Peter Harrison](https://github.com/micromouseonline) has gathered from many sources over the years, here the
submodule `external/mazefiles`. Only its `classic/` folder is loaded (its half-size and training mazes are not), and
only their text is kept: the maze is built from it when the scene is made.

```sh
ratasim mazes                        # every name; ratasim mazes japan: the ones with "japan"
ratasim mazes --show japan2000       # one drawn
ratasim kerise --maze japan2000
ratasim batch out $(ratasim mazes --paths 'alljapan-*')   # Ratatron over many
ratasim matrix out --robots zorobot,koguma,fujin --mazes oshwdem2026,apec2026   # robots x mazes x their runs
ratasim zorobot --known --speed 3 --trace run.npz > run.log && ratasim turns run.npz --log   # its turns' exits
```

`ratasim matrix` runs robots' searches and speed runs (at each of their speeds) in several mazes at once and makes a
table of which reach the goal, in what time, and where they first touch a wall: a change to the simulator that helps in
one maze only is a fit to that maze. `--robots all` takes every robot that looks for the goal, `--md` writes the table
in Markdown, and `--table` reads a matrix again, or while it runs. `--best` is shorter: each robot's first time at the
goal and its quickest, as in [simulated-times.md](simulated-times.md#in-other-mazes). Every robot is put down in its start cell as its
makers put it down; `--start wall|centre|MM` puts it elsewhere (its tail against the back wall, its axle on the cell's
middle, or its axle MM ahead of the middle). `ratasim turns` measures each turn of a traced run: how far off the ideal
line (a cell's centre line or a diagonal) the robot leaves it. Its makers tuned their turn tables until the real
robot's turns ended centred, so a simulated robot whose turns end off is off the real one, whether or not it reaches
the goal.

## Every robot's options

Every robot's runner (`ratasim/runner.py`) takes, besides its own modes (`ratasim ROBOT --help`): `--maze`,
`--headless`, `--record OUT.mp4` (`--record-speed`, `--camera fixed`), `--no-hud`, `--trace OUT.npz`, `--start`,
`--max-s`, `--log` and `--echo` (what its firmware prints, to a file or the terminal), `--expect goal|no-touch|clean`
(exit 1 unless it reached the goal, touched nothing, or both with its firmware never stopped: a check for your
firmware's own CI), `--json OUT.json` (its result for a script: its runs at the goal and their times, its touches,
where it ended, whether its firmware stopped) and `--console`: after its makers' start, each line typed goes to its
firmware as over its serial port or Bluetooth (`--port PATH`: that port also as a pseudo-terminal, for a terminal
program), and `:press`, `:cover`, `:lift`, `:put-down`, `:wait MS` and `:quit` are the simulator's. A robot whose
firmware reads no serial port says so. Ratatron's console is its own ([simulator.md](simulator.md)).

`--set NAME=VALUE` (repeatable) changes one of its `config.py`'s numbers for that run, without editing the file:
`ratasim zorobot --set MOTOR_R_OHM=3.1 --set TIRE_FRICTION=0.9`. What its `config.py` computes from the number follows
(UKMARSBOT's motor resistance from its mass). A dotted name reaches another module (`--set robot.IR_SIGMA_DEG=2.0`),
and a name that does not exist is refused with the nearest ones. Each value is printed at the start, with what it moved,
and goes into the `--json` result
([ratasim/overrides.py](../ratasim/overrides.py)).

A run ends at `--max-s` of simulated time, when its firmware stops, when its window is closed or with Ctrl-C: at each
of them its trace, its video and its `--json` are written, whole up to there. Their folders are made if they are missing.

`--trace OUT.npz` records its run every 10 ms with no window (with `--record`, its video too): its pose and joints, each motor's torque, each wheel's
speed, its turn rate, each IR sensor's distance to the wall, and, where its robot gives them, its firmware's inputs
and outputs (every robot: duties, steps or servo pulses, encoder counts, sensor readings; a pair, as an IR's lit and
dark reading, in two columns). `ratasim trace OUT.npz OUT.csv` turns it into a table.

`ratasim plot OUT.npz` draws a traced run as a page for your browser, one file with nothing else to install: its way over
the maze coloured by its speed, its touches, and its speed and any other of its signals under one another. Drag over a
chart to look closer, and the map follows. Two or three files are drawn on the same axes: a change beside what it was
before, over time or over distance, or your real robot's log beside the simulated one's
([ratasim/plot.py](../ratasim/plot.py)):

![Fujin's slow run in the OSHWDEM 2026 maze: its way coloured by its speed, its speed, its turn rate and its left motor's duty](images/plot.png)

```sh
ratasim starter --fw solver --headless --trace run.npz && ratasim plot run.npz --open
ratasim plot before.npz after.npz -o change.html
ratasim fujin --known --run --headless --dump-log sim.txt     # its own log, as the real robot prints it
ratasim plot sim.txt external/fujin/scripts/logs/2026-09-19/log_22-32-56.txt -o real.html
ratasim plot run.npz mybot.csv --as speed_mm_s=Vel*1000       # a log whose names and units are other
```

`ratasim bench ROBOT step|spin|ir` puts a robot's motors and sensors on a bench, with no maze and no firmware: both
motors at a duty on an open floor (`--duty`, `--air`), spinning in place, or facing a wall from 10 to 300 mm. Its output is CSV, to
set beside the same tests on the real robot ([ratasim/bench.py](../ratasim/bench.py)). `ratasim fit ROBOT step
REAL.csv --params MOTOR_R_OHM,GEAR_EFFICIENCY` fits unmeasured values to the real robot's log of the same test and
prints them as `--set` options ([ratasim/fit.py](../ratasim/fit.py)). The log can be as your robot prints it: `--as
speed_mm_s=vel*1000` says which of its columns is which and in what unit, and `--from 200` that the duty was set 200 ms
after its first row. Fit a motor with a duty its tyres hold, or with its wheels in the air (`--air`): once they slip, the
robot's speed is their grip's, and both tools say so.

`ratasim sweep OUT_DIR ROBOT --vary NAME=a,b,c [--vary ...] [--seeds N]` runs a robot with every combination of
those values, each with N seeds of its noise, in parallel. It writes their results to `OUT_DIR/sweep.csv` (time to
the goal, touches, whether its firmware stopped), to see how far a run is from failing
([ratasim/sweep.py](../ratasim/sweep.py)). For example, the starter's example firmware reaches the goal of `stairs`
in 19 s with its battery at 7.4 V, in 52 s at 6 V, and not in two minutes at 4.5 V: its duties are open-loop
(`ratasim sweep out starter --vary BATTERY_V=4.5,6,7.4 --maze stairs`).
Both run from any folder, with your own mazes and firmware (`ratasim matrix out --robots starter --mazes mine.txt
--fw firmware`; `ratasim sweep out starter ... -- --fw firmware`).

## The window and its HUD

![ZoroBot3's speed run in the window, its HUD on the right](images/hud-window.jpg)

A run opens in a window with a HUD beside it, in the robot monitor's look (`ratasim/hud.py`): the robot (its name,
maker, chip and LEDs), what it is doing and its stopwatch, the maze with its trail and its time, pose, cell and speed,
and its firmware's console (the simulator's own lines in magenta). Drag to turn the camera, right-drag (or shift-drag)
to move it, the wheel to zoom. Its keys, to look closely at what your firmware does:

| Key | |
|---|---|
| `space` | stops the run and goes on (the camera still turns) |
| `.` | one millisecond more |
| `+` `-` | its pace: from 0.02 times real time to as fast as it goes (`--record-speed`: the pace it starts at) |
| `t` | stops it at its next touch of a wall |
| `s` | its distance sensors' rays, up to what each one sees (`--rays`: from the start, and in its video) |
| `f` | follows the robot |

Its videos (`--record`) carry the same HUD, at 1920x1080.
`--no-hud`: MuJoCo's own window and the videos as before (1280x720, the maze in a corner).

## Tests and CI

`tests/quick.py` checks in seconds what needs no robot's own firmware: every robot's classes against
`ratasim/contract.py`, every robot's declaration (its package's `ROBOT`, `ratasim/registry.py`) and its CI job, every
maze, the stopwatch, `--json`, `--set`, the firmware builds, and the tools (new, bench, fit, matrix, sweep) and a
firmware's crash on the starter robot.

`tests/robots.py` puts each robot in the OSHWDEM 2026 maze and checks what it prints. CI runs the short check, one job
per robot:

```sh
python tests/robots.py [robot ...]           # short: builds, starts, runs and leaves the start cell
python tests/robots.py --full [robot ...]    # full: each robot's whole run (slower, for local use)
python tests/robots.py --maze NAME [robot ...]   # any check in another maze
```

The full check also runs the searches of the robots that reach the goal in a second maze, OSHWDEM 2019's.

`tests/reference.py` keeps each robot's run exactly, to check that a change meant to change nothing (a refactor)
changes nothing: every robot is deterministic, bit for bit, on one machine.

```sh
python tests/reference.py save [robot ...]    # before: its stopwatch, its end, a hash of its trace each second
python tests/reference.py check [robot ...]   # after: identical, or from which simulated second it differs
python tests/reference.py twice [robot ...]   # each run twice now: deterministic?
```
