# Your robot in ratasim

Ratasim runs a micromouse's own firmware, unchanged, on a simulated chip inside a MuJoCo model of the robot. There
are two ways to bring yours, depending on how close it is to a robot that is already here.

## 1. Your firmware on a robot that is here

If your robot is one of these, or a fork of one (its firmware changed, the robot the same), point the simulator at
your firmware's folder. The README's "Your own firmware" has the variable for each robot:

```sh
ZOROBOT3_DIR=~/src/my-zorobot ratasim zorobot --maze apec2026 --run
```

Your firmware is built the same way as its makers' (`ratasim/ROBOT/fw/Makefile`, its sources unchanged), and it
is built again in full whenever the folder changes. What the simulator needs from it:

- The same file layout as its makers' repository. The Makefile picks its sources by their paths.
- The same functions where the simulated chip wraps or replaces them. Each robot's `fw/` folder has its chip file
  (`zchip.c`, `bchip.c`, ...) with the list at its top, and the Makefile's `WRAPS` lists the functions it wraps.
- The same pins, timers and channels as its makers' board. The chip file simulates their board, not yours.

If your robot differs in its body (another wheel, gear ratio, sensor position or mass), change that in
`ratasim/ROBOT/config.py`. Each robot's `config.py` keeps its measured values (from its makers' CAD, PCB and
firmware) apart from the values that were assumed or fitted. Put your own measurements there and note where each
one comes from. [docs/robots.md](robots.md) says, for each robot, what is modelled and what is still open.

## 2. A robot of your own

Start from the robot here closest to yours, by chip and SDK. The simulated chip is the part that takes the most work,
and these already exist:

| Your firmware's SDK | Robot to start from | Its simulated chip |
|---|---|---|
| libopencm3 (STM32F1/F4) | NezumiBot (the smallest: 160 lines of chip), Bulebule, ZoroBot3 | `ratasim/opencm3/fakecm3.h` and the robot's `?chip.c` |
| STM32 Cube HAL | KOGUMA-CHAN Mk3, Ocelli, Ratatron | `kchip.c`, `ochip.c`, `sim_chip.c` (with `include/` stubs of the HAL's headers) |
| Arduino (AVR) | UKMARSBOT, the MMkit, Miniskybot | `uchip.cpp`, `mchip.cpp`, each with an `arduino/` core |
| Arduino (ESP32) | Gamusino | `gchip.cpp` |
| mbed | KERISE v1 | `kchip.cpp`, `mbed.h`, `rtos.h` |
| Your own board layer (BSP) | Fujin | `fbsp.cpp`: its board's functions on the simulator |
| dsPIC registers | Perenquén | `pchip.c` |

Copy that robot's package `ratasim/ROBOT/` to `ratasim/yourbot/` and change what differs. Its files:

- `config.py`: the robot's numbers. Its wheels, gears, motors, mass and inertia, sensors (positions, angles, their
  response to distance), and its makers' start sequence as data (`start()`, steps for `ratasim/start.py`: `lift`,
  `hand`, `press`, `put_down`, `wait`, `say`, ...). Keep the measured values apart from the assumed ones.
- `model.py`: its MuJoCo scene, made of the maze (`ratasim/model.py`) and its body. Its body is either boxes and
  cylinders from `config.py`, or meshes from its CAD: STEP files through gmsh (`ratasim/zorobot/cad.py`,
  `ratasim/fujin/`), STL files (`ratasim/miniskybot/cad.py`), or its PCB from KiCad (`ratasim/kicad_pcb.py`).
- `fw/`: its Makefile, which builds the firmware's sources unchanged plus its chip file into a shared library
  (`-Dmain=firmware_main`, `-fPIC -shared`, `-Wl,-Bsymbolic`). The chip file runs `main()` in a `ucontext`
  coroutine, as in `nezumibot/fw/nchip.c`: it gives back control whenever the firmware waits (its delays, its
  polling of the clock), and it calls the firmware's timer interrupts once per simulated millisecond. It also holds
  what the firmware reads and writes on the chip: PWM, encoders, ADC, GPIO, UART. Python drives it through a few
  `xsim_*` functions.
- `robot.py`: the robot. It builds the library (`fwlib.make`), boots it (`fwlib.FirmwareLib`), and each millisecond
  passes the sensors' readings in, runs 1 ms of firmware, and turns its PWM into motor torques for MuJoCo. It must
  follow `ratasim/contract.py`: `step()`, `pose()`, `crashed()`, `press()`, `cover()`, `lift()` and, if its start
  needs them, `put_down()`, `send()`, `set_switches()`. `ratasim/body.py` (`MazeBody`) already has most of these.
- `run.py`: its command line, built on `ratasim/runner.Runner`. The runner adds the options every robot has
  (`--maze`, `--headless`, `--record`, `--trace`, `--seed`, `--console`, ...).

Check it against the contract at any time:

```sh
python3.11 -c "from ratasim import contract; from ratasim.yourbot.robot import YRobot, YFirmware; \
print(contract.problems(YRobot, YFirmware))"      # [] when it follows it
```

Then list it in these places (each has a list of the robots):

- `ratasim/cli.py` (the command and its line in `ratasim help`) and `ratasim/paths.py` (its submodule, in `NEEDS`)
- `ratasim/hud.py` (`ROSTER`: name, maker, chip), `ratasim/modes.py` (its modes, for `ratasim yourbot --help`) and
  `ratasim/matrix.py` (its runs, for `ratasim matrix`)
- `tests/robots.py` (its check: what a run must print), `tests/reference.py` (its run, to compare bit for bit before
  and after a refactor) and `.github/workflows/ci.yml` (its CI job)
- `ratasim/scenes/common.py`, only if it is to appear in the scenes (maze-race, drag-race, minisumo)
- its firmware's repository as a submodule in `external/`
- the README's grid and section, and [docs/robots.md](robots.md)

## Checking it against the real robot

A simulated robot that reaches the goal is not yet a faithful one. Its makers tuned the firmware on the real robot,
so a faithful simulation ends its turns where the real robot does. Some ways to check:

- `ratasim yourbot --trace run.npz` and `ratasim turns run.npz`: how far off the ideal line each turn ends.
- `ratasim matrix out --robots yourbot --mazes ...`: its runs in many mazes. A change that helps in one maze only is
  a fit to that maze.
- `--seed N`: its sensors' noise, to see how close to the edge a run is.
- The real robot's logs, put next to the simulated robot's (its firmware prints the same lines in both). Fit the
  unmeasured values (tyre friction, the motors' constants, the sensors' response) to those logs rather than to
  whether the run succeeds. [docs/simulator.md](simulator.md) describes how this was done for Ratatron.

A robot that fails in the simulator but not on the real track points to a gap in the simulator. Write down what was
measured, what was assumed and what is still open in its section of [docs/robots.md](robots.md), as the other
robots' sections do.
