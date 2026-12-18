# Ratasim

[![CI](https://github.com/JavierIH/ratasim/actions/workflows/ci.yml/badge.svg)](https://github.com/JavierIH/ratasim/actions/workflows/ci.yml)

![Ratatron, Gamusino and ZoroBot3 in the OSHWDEM 2026 maze](docs/images/maze.jpg)

Micromouse robots in [MuJoCo](https://mujoco.org), each driven by **its own firmware**, compiled for the host and
unchanged, on a simulated chip (motors, encoders, IR sensors, gyro, flash, serial port), in mazes by the rules (16x16
cells of 180 mm).

## Robots

<table>
<tr>
<td align="center" width="33%"><a href="docs/robots.md#ratatron"><img src="docs/images/robots/ratatron.jpg" width="250"><br><b>Ratatron</b></a></td>
<td align="center" width="33%"><a href="docs/robots.md#zorobot3"><img src="docs/images/robots/zorobot3.jpg" width="250"><br><b>ZoroBot3</b></a></td>
<td align="center" width="33%"><a href="docs/robots.md#koguma-chan-mk3"><img src="docs/images/robots/koguma.jpg" width="250"><br><b>KOGUMA-CHAN Mk3</b></a></td>
</tr>
<tr>
<td align="center">by <a href="https://github.com/JavierIH">JavierIH</a> · <a href="https://github.com/JavierIH/ratatron">repo</a></td>
<td align="center">by <a href="https://oprobots.org">OPRobots</a> · <a href="https://github.com/OPRobots/ZoroBot3">repo</a></td>
<td align="center">by <a href="https://github.com/Tokoro0917">Tokoro0917</a> · <a href="https://github.com/Tokoro0917/KOGUMA.MkIIl">repo</a></td>
</tr>
<tr>
<td align="center">STM32F103 · 4 Sharp IR · no gyro</td>
<td align="center">STM32F405 · 4 IR · gyro · fan</td>
<td align="center">STM32F446 · 4 IR · gyro · fan</td>
</tr>
<tr>
<td align="center" width="33%"><a href="docs/robots.md#fujin"><img src="docs/images/robots/fujin.jpg" width="250"><br><b>Fujin</b></a></td>
<td align="center" width="33%"><a href="docs/robots.md#kerise-v1"><img src="docs/images/robots/kerise.jpg" width="250"><br><b>KERISE v1</b></a></td>
<td align="center" width="33%"><a href="docs/robots.md#futura"><img src="docs/images/robots/futura.jpg" width="250"><br><b>Futura</b></a></td>
</tr>
<tr>
<td align="center">by <a href="https://raiju.team">Team Raiju</a> · <a href="https://github.com/team-raiju/fujin">repo</a></td>
<td align="center">by <a href="https://github.com/kerikun11">kerikun11</a> · <a href="https://github.com/kerikun11/micromouse-kerise-v1">repo</a></td>
<td align="center">by <a href="https://micromouseusa.com">Green Ye</a> · <a href="https://micromouseusa.com/?page_id=1342">page</a></td>
</tr>
<tr>
<td align="center">STM32G474 · 4 IR · gyro · fan</td>
<td align="center">STM32F405 · 4 IR · gyro</td>
<td align="center">STM32F405 · 4 IR · gyro</td>
</tr>
<tr>
<td align="center" width="33%"><a href="docs/robots.md#ukmarsbot"><img src="docs/images/robots/ukmarsbot.jpg" width="250"><br><b>UKMARSBOT</b></a></td>
<td align="center" width="33%"><a href="docs/robots.md#gamusino"><img src="docs/images/robots/gamusino.jpg" width="250"><br><b>Gamusino</b></a></td>
<td align="center" width="33%"><a href="docs/robots.md#bulebule"><img src="docs/images/robots/bulebule.jpg" width="250"><br><b>Bulebule</b></a></td>
</tr>
<tr>
<td align="center">by <a href="https://ukmars.org">UKMARS</a> · <a href="https://github.com/ukmars/ukmarsbot">repo</a></td>
<td align="center">by <a href="https://github.com/turmandreams">turmand<wbr>reams</a> · <a href="https://github.com/turmandreams/gamusino">repo</a></td>
<td align="center">by <a href="https://github.com/Bulebots">Bulebots</a> · <a href="https://github.com/Bulebots/bulebule">repo</a></td>
</tr>
<tr>
<td align="center">ATmega328P · 4 IR · N20 motors</td>
<td align="center">ESP32 · 4 IR · gyro · fan</td>
<td align="center">STM32F103 · 4 IR · gyro · 4 wheels</td>
</tr>
<tr>
<td align="center" width="33%"><a href="docs/robots.md#nezumibot"><img src="docs/images/robots/nezumibot.jpg" width="250"><br><b>NezumiBot</b></a></td>
<td align="center" width="33%"><a href="docs/robots.md#perenquén"><img src="docs/images/robots/perenquen.jpg" width="250"><br><b>Perenquén</b></a></td>
<td align="center" width="33%"><a href="docs/robots.md#miniskybot"><img src="docs/images/robots/miniskybot.jpg" width="250"><br><b>Miniskybot</b></a></td>
</tr>
<tr>
<td align="center">by <a href="https://oprobots.org">OPRobots</a> · <a href="https://github.com/OPRobots/NezumiBot">repo</a></td>
<td align="center">by <a href="https://github.com/supernudo">supernudo</a> · <a href="https://github.com/supernudo/perenquen">repo</a></td>
<td align="center">by <a href="https://github.com/Obijuan">Obijuan</a> · <a href="https://github.com/Obijuan/Miniskybot">repo</a></td>
</tr>
<tr>
<td align="center">STM32F401 · 4 Sharp IR · N20 motors</td>
<td align="center">dsPIC33<wbr>EP512<wbr>MC806 · 4 IR · gyro · 4 wheels</td>
<td align="center">ATmega328 · 1 ultrasonic · hacked servos</td>
</tr>
<tr>
<td align="center" width="33%"><a href="docs/robots.md#ratatron-ii"><img src="docs/images/robots/ratatron2.jpg" width="250"><br><b>Ratatron II</b></a></td>
<td align="center" width="33%"><a href="docs/robots.md#ocelli"><img src="docs/images/robots/ocelli.jpg" width="250"><br><b>Ocelli</b></a></td>
<td align="center" width="33%"><a href="docs/robots.md#mmkit"><img src="docs/images/robots/mmkit.jpg" width="250"><br><b>MMkit</b></a></td>
</tr>
<tr>
<td align="center">by <a href="https://github.com/JavierIH">JavierIH</a> · <a href="https://github.com/JavierIH/ratatron2">repo</a></td>
<td align="center">by <a href="https://github.com/Kuwamai">Kuwamai</a> · <a href="https://github.com/Kuwamai/micromouse_ocelli">repo</a></td>
<td align="center">by UTAD, Globaltronic · <a href="https://github.com/micromouseonline">Peter Harrison</a> · <a href="https://github.com/micromouseonline/ported-micromouse">repo</a></td>
</tr>
<tr>
<td align="center">STM32F446 · 4 IR · gyro · fan · 4 wheels</td>
<td align="center">STM32F405 · 4 IR · gyro · 4 wheels</td>
<td align="center">ATmega32U4 · 4 IR · steppers</td>
</tr>
</table>

Each robot's firmware comes from its own repository, a submodule of `external/` pinned to a commit (Futura's, which
has none, from its page at build time, pinned by its hash); its authors are credited in [robots.md](docs/robots.md),
with what was taken from where. Which of them reach the goal in the simulator, in its default maze, in which mode and in
what time: [simulated-times.md](docs/simulated-times.md).

## Getting started

Linux (the firmware runs in a `ucontext` coroutine; on Windows, WSL2), Python 3.10+ (CI runs 3.11), a C compiler and
`make`, `ffmpeg` for videos, Tk for the HUD's window, and the X and GL libraries MuJoCo and gmsh load even without a
screen. Fujin's firmware is C++23: g++ 13 or clang++ 15 or later.

```sh
sudo apt install git python3-venv python3-tk build-essential ffmpeg \
                 libgl1 libegl1 libglu1-mesa libxrender1 libxcursor1 libxft2 libxinerama1
git clone https://github.com/JavierIH/ratasim
cd ratasim
git submodule update --init      # optional: each command asks for the ones it needs (all of them: ~500 MB)
python3 -m venv .venv
. .venv/bin/activate
pip install -e .[cad]            # with gmsh, to make some robots' meshes from their 3D models
ratasim doctor                   # what is still missing, and how to get it
```

The submodules are the robots' own repositories (their firmware, PCBs and 3D models) and the mazes. Some robots fetch
more the first time they run, kept in their build folders: Futura's files from its maker's site, Bulebule's and
UKMARSBOT's parts from KiCad's 3D libraries (and Bulebule's PCB layout), Fujin's board, Miniskybot's SkyMega board,
Gamusino's IMU driver.
ZoroBot3's 3D model is the one file to fetch by hand: in [its Onshape
document](https://cad.onshape.com/documents/c2349433f4c043eb0ce1efdc/w/394e4193cf2128d0e3f2c628/e/d0ea661264a18ad6b8f6ed22),
export its "Full Assembly" as one STEP file to `ratasim/zorobot/cad/Full_Assembly.step`.

On macOS or Windows, or without root on Linux, a container (`Dockerfile`; Docker or Podman) runs it headless,
your clone of the repository mounted in it:

```sh
docker build -t ratasim .
docker run --rm -it -v "$PWD":/ratasim -u "$(id -u):$(id -g)" ratasim doctor
docker run --rm -it -v "$PWD":/ratasim -u "$(id -u):$(id -g)" ratasim ukmarsbot --headless --record ukmarsbot.mp4
```

### Quick start

```sh
ratasim help                                  # the robots and the tools
ratasim ukmarsbot --help                      # one robot's modes and options; nothing simulated
ratasim ukmarsbot --maze oshwdem2026          # its search, in a window with its HUD
ratasim ukmarsbot --maze oshwdem2026 --headless --record ukmarsbot.mp4   # no window: a video
```

The first run builds its firmware (a few seconds; again only when a source changes) and its meshes. A run prints what
the simulator does to the robot (its start: buttons, a hand at a sensor), what its firmware says (`it says:`), the
stopwatch and every touch of a wall, then where it ended:

```
[   0.00] switched on with its button held: its maze map cleared
[   2.20] a hand in front of its left front sensor, then away: GO
[   2.80] function 2: its search: to the goal and back to the start
[   3.71] stopwatch: run 1 started (left the start cell)
[  59.81] touches wall_h_13_3 at [2430, 467, 32]
[ 128.97] stopwatch: run 1 at the goal (8, 8) in 125.259 s
[ 185.10] it says: Arrived! (2)
end: 186.3 s simulated in 188 s, pose [91, 90, 0]
```

(times in simulated seconds; a touch is x, y in mm from the maze's south-west corner and the heading in degrees). Each
robot's own section (below, and [docs/robots.md](docs/robots.md)) has its modes and what it does in the simulator.

### Your own firmware

Every robot builds its makers' firmware from its submodule, or from a folder you give it: your fork, with your
changes, built for the simulated chip as theirs is. A change to a robot's firmware is then tried in any maze, traced
(`--trace`), and its turns measured (`ratasim turns`) before it goes onto the robot.

| Robot | Its firmware's folder |
|---|---|
| ZoroBot3 | `ZOROBOT3_DIR` |
| KOGUMA-CHAN Mk3 | `KOGUMA_DIR` |
| Fujin | `FUJIN_DIR` |
| KERISE v1 | `KERISE_DIR` |
| Bulebule | `BULEBULE_DIR` |
| NezumiBot | `NEZUMIBOT_DIR` |
| Perenquén | `PERENQUEN_DIR` (its library: `AVERSIVE_DIR`) |
| UKMARSBOT | `MAZERUNNER_DIR` |

```sh
ZOROBOT3_DIR=~/src/ZoroBot3 ratasim zorobot --maze apec2026 --run
```

When the folder is not the last build's, its firmware is made again in full. The other robots build theirs from a
fixed folder.

A firmware of your own, with no robot here to fork, runs on the starter robot. Write it against a small HAL
([ratasim/starter/fw/hal.h](ratasim/starter/fw/hal.h): motors, encoders, four distance sensors, a gyro, a button, a
LED, printf, a millisecond tick), and implement that HAL once on your robot. The same C files then run in the
simulator, in NezumiBot's body, with no simulated chip to write:

```sh
ratasim starter                                   # its example: a left wall follower (ratasim/starter/fw/example)
ratasim starter --fw ~/src/mybot/firmware --maze stairs --expect goal   # your .c files
``` How a run works and what is not modelled: [docs/how-it-works.md](docs/how-it-works.md). Bringing a robot
of your own, in this repository or in yours (`RATASIM_ROBOTS=~/src/yourbot ratasim yourbot`):
[docs/your-robot.md](docs/your-robot.md).

### Mazes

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
table of which reach the goal, in what time, and where they first touch a wall: a change to the simulator that helps
in one maze only is a fit to that maze. Every robot is put down in its start cell as its makers put it down; `--start
wall|centre|MM` puts it elsewhere (its tail against the back wall, its axle on the cell's middle, or its axle MM ahead
of the middle). `ratasim turns` measures each turn of a traced run: how far off the ideal line (a cell's centre line or
a diagonal) the robot leaves it. Its makers tuned their turn tables until the real robot's turns ended centred, so a
simulated robot whose turns end off is off the real one, whether or not it reaches the goal.

### Every robot's options

Every robot's runner (`ratasim/runner.py`) takes, besides its own modes (`ratasim ROBOT --help`): `--maze`,
`--headless`, `--record OUT.mp4` (`--record-speed`, `--camera fixed`), `--no-hud`, `--trace OUT.npz`, `--start`,
`--max-s`, `--log` and `--echo` (what its firmware prints, to a file or the terminal), `--expect goal|no-touch|clean`
(exit 1 unless it reached the goal, touched nothing, or both with its firmware never stopped: a check for your
firmware's own CI), `--json OUT.json` (its result for a script: its runs at the goal and their times, its touches,
where it ended, whether its firmware stopped) and `--console`: after its makers' start, each line typed goes to its
firmware as over its serial port or Bluetooth (`--port PATH`: that port also as a pseudo-terminal, for a terminal
program), and `:press`, `:cover`, `:lift`, `:put-down`, `:wait MS` and `:quit` are the simulator's. A robot whose
firmware reads no serial port says so. Ratatron's console is its own (below).

`--set NAME=VALUE` (repeatable) changes one of its `config.py`'s numbers for that run, without editing the file:
`ratasim zorobot --set MOTOR_R_OHM=3.1 --set TIRE_FRICTION=0.9`. A dotted name reaches another module
(`--set robot.IR_SIGMA_DEG=2.0`). Each value is printed at the start and goes into the `--json` result
([ratasim/overrides.py](ratasim/overrides.py)).

`--trace OUT.npz` records its run every 10 ms with no window: its pose and joints, each motor's torque, each wheel's
speed, its turn rate, each IR sensor's distance to the wall, and, where its robot gives them, its firmware's inputs
and outputs (all but Gamusino, the MMkit, Miniskybot and Ratatron: duties, encoder counts, sensor readings; a pair, as an IR's lit and dark reading, in two columns). `ratasim trace OUT.npz OUT.csv`
turns it into a table to plot or to set beside your robot's own log.

`ratasim bench ROBOT step|spin|ir` puts a robot's motors and sensors on a bench, with no maze and no firmware: both
motors at a duty (`--duty`, `--air`), spinning in place, or facing a wall from 10 to 300 mm. Its output is CSV, to
set beside the same tests on the real robot ([ratasim/bench.py](ratasim/bench.py)). `ratasim fit ROBOT step
REAL.csv --params MOTOR_R_OHM,GEAR_EFFICIENCY` fits unmeasured values to the real robot's log of the same test and
prints them as `--set` options ([ratasim/fit.py](ratasim/fit.py)).

`ratasim sweep OUT_DIR ROBOT --vary NAME=a,b,c [--vary ...] [--seeds N]` runs a robot with every combination of
those values, each with N seeds of its noise, in parallel. It writes their results to `OUT_DIR/sweep.csv` (time to
the goal, touches, whether its firmware stopped), to see how far a run is from failing
([ratasim/sweep.py](ratasim/sweep.py)). For example, the starter's example firmware reaches the goal of `stairs`
with its battery at 7.4 V but not at 6 V: its duties are open-loop.

### The window and its HUD

![ZoroBot3's speed run in the window, its HUD on the right](docs/images/hud-window.jpg)

A run opens in a window with a HUD beside it, in the robot monitor's look (`ratasim/hud.py`): the robot (its name,
maker, chip and LEDs), what it is doing and its stopwatch, the maze with its trail and its time, pose, cell and speed,
and its firmware's console (the simulator's own lines in magenta). Drag to turn the camera, right-drag (or shift-drag)
to move it, the wheel to zoom, `f` to follow the robot. Its videos (`--record`) carry the same HUD, at 1920x1080.
`--no-hud`: MuJoCo's own window and the videos as before (1280x720, the maze in a corner).

### Running Ratatron

<img src="docs/images/maze-ratatron.jpg" alt="Ratatron searching the OSHWDEM 2026 maze" align="right" width="280">

```sh
ratasim ratatron --maze oshwdem2026
ratasim ratatron --maze oshwdem2026 --race 4
```

A viewer opens and the terminal becomes its console. The firmware is compiled on the first run; the robot searches to
the goal and back, then races on the saved map with `--race`. Page Up / Page Down are its SELECT and START buttons,
End puts it back at the start.

### Running ZoroBot3

<img src="docs/images/maze-zorobot3.jpg" alt="ZoroBot3 exploring the OSHWDEM 2026 maze" align="right" width="280">

```sh
ratasim zorobot --maze oshwdem2026 --run --record zorobot.mp4 [--camera fixed]
```

Export its Onshape "Full Assembly" as STEP to `ratasim/zorobot/cad/Full_Assembly.step` first. Started with a hand at
its right front sensor; `--run` explores, then speed runs. Its menu as its makers ran it at OSHWDem 2026 (explore
complete, time-based floodfill, diagonals, speed 5), its firmware at 1056343 (2026-03): its search reaches the goal in
64.2 s and its speed run in 5.13 s (about 5.5 s on the real robot's video). `--known --speed N`: its speed run alone,
on the maze in its EEPROM.

### Running KOGUMA-CHAN Mk3

<img src="docs/images/maze-koguma.jpg" alt="KOGUMA-CHAN Mk3 searching the OSHWDEM 2026 maze" align="right" width="280">

```sh
ratasim koguma --maze oshwdem2026 --record koguma.mp4
```

The All Japan classic champion, Akihiro Suda's, with its contest firmware on a simulated STM32F446 (ST's HAL):
picked by turning its right wheel and started with a hand, as its maker does. Its search reaches the goal in
86.6 s and is back at 128.5 s; its fastest run, on a map of the whole maze, in 6.63 s.

### Running Ocelli

<img src="docs/images/maze-ocelli.jpg" alt="Ocelli searching the OSHWDEM 2026 maze" align="right" width="280">

```sh
ratasim ocelli --maze oshwdem2026 --mode 2 --record ocelli.mp4
```

Kuwamai's four-wheel skid steer mouse (RT Corporation), its firmware on a simulated STM32F405 (ST's HAL), its two
wheels a side on one motor: its mode picked and started with its switches, as its maker does. Its search to its test
goal (0, 5) (mode 2, 0.3 m/s) gets there in 14.3 s. Its search to the maze's goal (mode 3, 0.7 m/s) ends on a post
after its first turn: its first half cell runs 147 mm, its acceleration to its search speed planned past that half
cell's end (its firmware's; at 0.3 m/s it is not). Its maker retired it at its first contest, on a wall.

### Running the MMkit

<img src="docs/images/maze-mmkit.jpg" alt="The MMkit searching the OSHWDEM 2026 maze" align="right" width="280">

```sh
ratasim mmkit --maze oshwdem2026 --record mmkit.mp4
```

UTAD and Globaltronic's stepper mouse, the Portuguese contests' kit, running Peter Harrison's PORTed firmware on a
simulated ATmega32U4 (an Arduino Leonardo's): its button, then a finger in front of its right front sensor, as its
maker starts it. Its steppers are pulled step by step, and lose steps if held back; its body and sensors measured
from its one photo. Its search reaches the goal in 257 s, touching twice as it turns on the spot, and is back at 384 s; its run with
turns on the spot then loses itself: its firmware's runs do not steer by the walls.

### Running Fujin

<img src="docs/images/maze-fujin.jpg" alt="Fujin searching the OSHWDEM 2026 maze" align="right" width="280">

```sh
ratasim fujin --maze oshwdem2026 --record fujin.mp4
```

Its RCX 2026 firmware (C++23: g++ 13 or clang++ 15) searches to the goal and back: `--mode slow` (0.3 m/s)
and medium finish (the goal in 105.4 s, 66.8 s); fast not yet. `--run` then makes its speed run on the map it saved
(`--known`: on the maze written in its EEPROM, no search), started from its menu: slow reaches the goal in 21.3 s,
medium in 9.0 s; fast and super not yet.

### Running KERISE v1

<img src="docs/images/maze-kerise.jpg" alt="KERISE v1 searching the OSHWDEM 2026 maze" align="right" width="280">

```sh
ratasim kerise --maze oshwdem2026 --record kerise.mp4
```

kerikun11's 2016 classic micromouse with its All Japan contest firmware on a simulated STM32F405 (mbed OS 5.1).
It searches to the goal (84.3 s) and back (158 s), then makes its fast runs (41.4 s, 34.6 s). `--echo` prints its
console.

### Running Futura

<img src="docs/images/maze-futura.jpg" alt="Futura in the north rows of the OSHWDEM 2026 maze" align="right" width="280">

```sh
ratasim futura --maze oshwdem2026 --echo --record futura.mp4
```

UCLA IEEE's kit mouse with its students' controller sample ([robots.md](docs/robots.md#futura)): it drives cell to
cell and pivots at walls, searching nothing. `--echo` prints its serial port.

### Running UKMARSBOT

<img src="docs/images/maze-ukmarsbot.jpg" alt="UKMARSBOT searching the OSHWDEM 2026 maze" align="right" width="280">

```sh
ratasim ukmarsbot --maze oshwdem2026 --record ukmarsbot.mp4
```

mazerunner-core on a simulated ATmega328P: flood fill to the goal and back. `--function 3` runs its left wall
follower instead.

### Running Gamusino

<img src="docs/images/maze-gamusino.jpg" alt="Gamusino on the maze's longest straight" align="right" width="280">

```sh
ratasim gamusino --maze oshwdem2026 --record gamusino.mp4
```

Its ESP32 sketch, started from its menu with its wheels as its maker does: 1.62 m ahead on the maze's longest
straight, a brake and a 180 deg turn on the spot. `--option N` runs its menu's tests (`ratasim gamusino --help`).

### Running Bulebule

<img src="docs/images/maze-bulebule.jpg" alt="Bulebule exploring the OSHWDEM 2026 maze" align="right" width="280">

```sh
ratasim bulebule --maze oshwdem2026 --record bulebule.mp4
```

Its firmware on a simulated STM32F103 explores to the centre and back, saving the path in flash; `--run` races from
there to the goal in 15.6 s (its way back does not get home yet: [robots.md](docs/robots.md#bulebule)).

### Running NezumiBot

<img src="docs/images/maze-nezumibot.jpg" alt="NezumiBot following the left wall" align="right" width="280">

```sh
ratasim nezumibot --maze oshwdem2026 --hand left --record nezumibot.mp4
```

Its wall follower as its makers left it after its repair (2025), its menu picked with hands at its sensors and
started by its start/stop module's remote. `--party` swaps walls every 3 s after 15 s.

### Running Perenquén

<img src="docs/images/maze-perenquen.jpg" alt="Perenquén keeping to the right wall" align="right" width="280">

```sh
ratasim perenquen --maze oshwdem2026 --side right --gain 30 --record perenquen.mp4
```

A wall follower on a simulated dsPIC, started as its maker does (`start right 30` in its terminal, then a hand).
`--speed 1000` sets 2 m/s.

### Running Miniskybot

<img src="docs/images/maze-miniskybot.jpg" alt="Miniskybot in the OSHWDEM 2026 maze" align="right" width="280">

```sh
ratasim miniskybot --maze oshwdem2026 --echo --record miniskybot.mp4
```

Obijuan's printable robot (servos, ultrasonic ranger, ATmega328): straight to a wall, then turns by time to an open
way. `--echo` prints what it says.

### Running Ratatron II

<img src="docs/images/maze-ratatron2.jpg" alt="Ratatron II in the start cell, its LEDs lit" align="right" width="280">

```sh
ratasim ratatron2 --maze oshwdem2026 --leds 0b111111
```

Ratatron's successor, being built: for now its 3D model only, from its FreeCAD file, in the start cell. Its
firmware is not simulated yet. `--leds` lights its six LEDs on its tail; `--image out.jpg` takes a picture
instead of the viewer.

## Tests and CI

`tests/quick.py` checks in a second what needs no simulation: every robot's classes against `ratasim/contract.py`,
every robot's declaration (its package's `ROBOT`, `ratasim/registry.py`) and its CI job, every maze, the stopwatch,
`--json` and the firmware builds.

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

## Scenes

Several robots at once, picked by name (`--robots fujin,zorobot,ukmarsbot`, or `all`). The race in the maze replays
each robot's own traced run together in one maze. Minisumo puts them all on a dohyo until one is left, with a simple
control of its own. Drag race, crash and loop use each robot's speed profile, without its firmware.

```sh
ratasim maze-race maze-race.mp4     # Ratatron, ZoroBot3, Bulebule, Fujin, UKMARSBOT: their searches, x4
ratasim drag-race race.mp4          # 3 m, all twelve: start lights, lanes, a checkered finish
ratasim minisumo sumo.mp4           # all twelve on one dohyo, the last one left wins
ratasim minisumo --still podium.jpg --podium    # a picture of the podium after the bout
ratasim crash crash.mp4 --ramp      # Ratatron and ZoroBot3 head-on on the maze's longest straight, over a ramp
ratasim loop loop.mp4               # Ratatron and ZoroBot3 through a loop-the-loop beside the maze
ratasim portraits                   # the pictures above
```

| ![A race in the maze](docs/images/maze-race.jpg) | ![Drag race](docs/images/drag-race.jpg) |
|:-:|:-:|
| ![Minisumo](docs/images/minisumo.jpg) | ![Head-on on a ramp](docs/images/crash-ramp.jpg) |
| ![The podium after the bout](docs/images/minisumo-podium.jpg) | ![Loop-the-loop](docs/images/loop.jpg) |

## Credits and licences

Ratasim is free software under the GNU General Public License v3 or later (`LICENSE`, Copyright (C) 2026 JavierIH); each
robot keeps its authors' licence, as below, and what is a submodule or is downloaded at build time is not relicensed.

Every robot belongs to its authors (above); their repositories are submodules and nothing of them is copied here.
ZoroBot3, Bulebule and NezumiBot are GPLv3; Gamusino's, Fujin's, KERISE v1's and KOGUMA's repositories carry no licence, nor does Futura's page (Gamusino's, KERISE's, KOGUMA's and Futura's authors allow Ratasim to use them; Fujin's development belongs to its authors, licence unknown); Perenquén's design is CC BY-SA
4.0 (Javier Baliñas), its firmware and its library aversive4dspic (Droids Corporation, Microb Technology, Eirbot,
Eurobotics Engineering) GPLv2+; Gamusino's gyro library, STM32duino LSM6DSR (STMicroelectronics, BSD-3), is
downloaded at build time. From Futura's page (Green Ye, micromouseusa.com), its firmware template, its
controller sample, its board's Gerber files and its printed parts are downloaded at build time, pinned by their
SHA-256, and stay out of git; ST's library is not used
(`ratasim/futura/fw` simulates the part of its API the template calls). Fujin's team's photos of its board
(raiju.team), its art's only source, are downloaded at build time, pinned by their SHA-256, and stay out of git.
Miniskybot's repository is GPL or CC BY-SA (its README; its page CC BY-SA 3.0 ES). Ratatron II's firmware is
GPLv3, its board and mechanics CC BY-SA 4.0. Ocelli's repository (firmware and KiCad board) is MIT (Kuwamai); its board's
parts' 3D models, KiCad's library (CC BY-SA 4.0 with an exception for the designs that use them), are downloaded at build
time. The PORTed firmware the MMkit runs is MIT (Peter Harrison); the MMkit's own design (UTAD, Globaltronic) is not
published: its model is ours, drawn from the PORTed repository's photo. The competition mazes are Peter Harrison's collection ([micromouseonline/mazefiles](https://github.com/micromouseonline/mazefiles)), gathered with its contributors from the contests' own maps; it carries no licence, so it is a submodule and none of its files is copied here. The meshes made from ZoroBot3's, Gamusino's, Bulebule's, Fujin's, Miniskybot's, KERISE v1's, KOGUMA's and Ocelli's CAD stay out of git; NezumiBot's, Perenquén's and Ratatron II's are in `ratasim/nezumibot/assets`, `ratasim/perenquen/assets` and
`ratasim/ratatron2/assets`, under their licences.
