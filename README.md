# Ratasim

[![CI](https://github.com/JavierIH/ratasim/actions/workflows/ci.yml/badge.svg)](https://github.com/JavierIH/ratasim/actions/workflows/ci.yml)

![Ratasim: Ratatron, Gamusino and ZoroBot3 in the OSHWDEM 2026 maze](docs/images/maze.jpg)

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

Linux (the firmware runs in a `ucontext` coroutine; on Windows, WSL2), Python 3.11 or later (MuJoCo's own minimum), a C
compiler and `make`, `ffmpeg` for videos, Tk for the HUD's window, and the X and GL libraries MuJoCo and gmsh load even
without a screen. Fujin's firmware is C++23: g++ 13 or clang++ 15 or later.

```sh
sudo apt install git python3-venv python3-tk build-essential ffmpeg \
                 libgl1 libegl1 libglu1-mesa libxrender1 libxcursor1 libxft2 libxinerama1
git clone https://github.com/JavierIH/ratasim
cd ratasim
git submodule update --init      # optional: each command asks for the ones it needs (all of them: ~500 MB)
python3 -m venv .venv            # Ubuntu 22.04: sudo apt install python3.11-venv python3.11-tk; python3.11 -m venv .venv
. .venv/bin/activate
pip install -e .[cad]            # with gmsh, to make some robots' meshes from their 3D models
ratasim doctor                   # what is still missing, and how to get it
```

ZoroBot3's 3D model is a file to fetch by hand (without it, simple shapes: its run is the same), and macOS or Windows
run it in a container: both in
[docs/developers.md](docs/developers.md#installing).

### Quick start

```sh
ratasim help                                  # the robots and the tools
ratasim ukmarsbot --help                      # one robot's modes and options; nothing simulated
ratasim ukmarsbot --maze oshwdem2026          # its search, in a window with its HUD
ratasim ukmarsbot --maze oshwdem2026 --headless --record ukmarsbot.mp4   # no window: a video
```

The first run builds its firmware and meshes (a few seconds; again only when a source changes). Each robot's modes and
what it does in the simulator: [docs/robots.md](docs/robots.md).

### Your firmware

```sh
ratasim zorobot --fw ~/src/ZoroBot3 --run             # a robot of these with your changes: your clone of its repository
ratasim matrix out --robots zorobot --fw makers,~/src/ZoroBot3   # beside its makers', in several mazes: a table
ratasim starter --fw solver                           # a firmware to start from: it searches the maze, then races
ratasim starter --fw ~/src/mybot/firmware --echo      # your own C or C++, on a small HAL, in a ready-made robot
ratasim starter --fw ~/Arduino/mybot --echo           # an Arduino sketch as it is, and a wiring.h: what is on each pin
ratasim starter --fw ~/STM32CubeIDE/mybot --echo      # an STM32CubeIDE project as it is, with a wiring.h too
ratasim new ~/src/mybot                               # a robot of your own: a copy that runs, its numbers to change
ratasim ~/src/mybot                                   # and there it goes
ratasim starter --headless --trace run.npz && ratasim plot run.npz --open   # a run drawn: its way, its speed, its signals
```

A crash of the firmware or a loop that never ends is reported with its function and line. The options and tools (traces,
your mazes, bench tests against the real robot, your CI): [docs/developers.md](docs/developers.md); your own robot in
the simulator: [docs/your-robot.md](docs/your-robot.md).

## Documentation

- [docs/robots.md](docs/robots.md): every robot, how it runs, what was taken from where
- [docs/simulated-times.md](docs/simulated-times.md): which reach the goal, and in what time
- [docs/developers.md](docs/developers.md): your own firmware, mazes, every option, tracing, bench and fitting, tests
- [docs/how-it-works.md](docs/how-it-works.md): how a run works, and what is not modelled
- [docs/your-robot.md](docs/your-robot.md): bringing a robot of your own
- [docs/licenses.md](docs/licenses.md): credits and licences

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

## Licence

GPL v3 or later; each robot keeps its authors' licence: [docs/licenses.md](docs/licenses.md).
