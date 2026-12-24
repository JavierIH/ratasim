# Your robot in ratasim

Ratasim runs a micromouse's own firmware, unchanged, on a simulated chip inside a MuJoCo model of the robot
([how-it-works.md](how-it-works.md): a run millisecond by millisecond, and what is not modelled). There
are three ways to bring yours, depending on how close it is to a robot that is already here. For a robot of your own
the shortest is `ratasim new ~/src/mybot`: a robot that runs, in a folder of yours, to change into yours
([section 2](#2-a-robot-of-your-own)).

## 0. Your firmware on the starter robot

To try your own control code before it has a robot here, use the starter. It takes an Arduino sketch
([below](#an-arduino-sketch-as-it-is)), an STM32CubeIDE or CubeMX project ([below](#an-stm32cube-project-as-it-is)), or
a firmware in C or C++ written against ratasim's minimal HAL,
[ratasim/starter/fw/hal.h](../ratasim/starter/fw/hal.h), with these calls:

- `hal_ms`, `hal_delay_ms`, `hal_on_tick` (a handler every millisecond);
- `hal_motors` (duty, -1000..1000) and `hal_encoder` (ticks);
- `hal_ir_mm` (four sensors' distance to a wall), `hal_gyro_dps`;
- `hal_fan` (its downforce in `config.py`: the starter has none until you say) and `hal_battery_mv`;
- `hal_button`, `hal_led`, `hal_printf`, and `hal_getchar` for what you send to it (`--console`).

It runs in a ready-made robot, on two N20 motors, with NezumiBot's dimensions. The top of `hal.h` gives its encoders,
its sensors' positions and what they read in a cell. Implement the same calls on your robot's chip, and one firmware
runs on both.

```sh
ratasim starter --fw ~/src/mybot/firmware --maze stairs --expect goal --echo
```

`--fw` builds every `.c` and `.cpp` file in that folder and in its `src/`, with `hal.h`, those folders, `include/` and
`inc/` on the include path. Files elsewhere, or flags they need, go in a `ratasim.mk` in the folder (the top of
[ratasim/starter/fw/Makefile](../ratasim/starter/fw/Makefile) says how), so the file for your robot's own chip can stay
beside them, in a folder that is not built here. `main()` is yours.
There are two examples to read, or to start from:

- [example](../ratasim/starter/fw/example/main.c), what `ratasim starter` runs, is a left wall follower in about 100
  lines. It goes cell by cell, holds its heading by its gyro, centres itself between the side walls and squares up on
  front walls. It reaches the goal of `stairs`, and in the other mazes it follows walls for minutes without a touch.
- [solver](../ratasim/starter/fw/solver/main.c), `ratasim starter --fw solver`, solves the maze in under 500 lines.
  It searches its way to the goal and back until it has seen all of the quickest way, then races on it, with no stop
  in each cell. `maze.c` has the walls and the flood fill, `motion.c` the straights and the curves, and `robot.h` its
  numbers. It asks for more of your robot than the first: measure what `robot.h` lists and put it there. In every
  classic maze of `ratasim mazes` whose goal can be reached it searches and races twice with no touch, but its speeds
  are modest (1.2 m/s, 0.55 in its curves) and it has no diagonals: they are yours to add.

`ratasim matrix out --robots starter --fw solver,~/src/mybot/firmware` sets yours beside one of them in several mazes.

### An Arduino sketch, as it is

`--fw` also takes a sketch: a folder with its `.ino` (and its other tabs), or a PlatformIO project (`src/`, `lib/`).
Beside it goes one more file, `wiring.h`, that says what is on each pin. The sketch does not include it, and nothing
else changes:

```cpp
motor(LEFT, 5, 7, 8);       // PWM, forward, backward
motor(RIGHT, 6, 9, 10);
encoder(LEFT, 2, 4);        // if the robot runs away, one of them counts back: swap its two pins
encoder(RIGHT, 3, 11);
sharp(FL, A0);              // or reflective(...), digital_ir(...), ultrasonic(...)
mpu6050();
button(12);
```

`ratasim starter --fw sketch` runs [the example](../ratasim/starter/fw/sketch/sketch.ino), a left wall follower with a
TB6612, encoders on interrupts, four Sharps and an MPU-6050. Copy
[its wiring.h](../ratasim/starter/fw/sketch/wiring.h), which lists every device there is, and put your pins in it.

What runs is an Arduino core on the starter's HAL ([wired.cpp](../ratasim/starter/fw/arduino/wired.cpp)): the pins,
`analogRead`, `analogWrite`, `Serial`, `Wire` (the MPU-6050), `EEPROM` (blank at each start), `attachInterrupt`,
`pulseIn`, `String`, the TimerOne and MsTimer2 libraries, the ESP32's `ledc` calls, and of an ATmega328P's registers its
ports, its three timers (their interrupts, and their PWM on their pins), pin changes and the ADC. Interrupts come in the middle of the code, each encoder
edge at its time. Other libraries go in the project's `lib/`, if they do not write to other registers.

What is different from the board:

- Each call takes about what it takes on a 16 MHz AVR (an `analogRead` 112 us, a pin 4 us, I2C and serial by their
  speeds), but computation takes no time: a loop that is too slow for its robot is not too slow here.
- An `int` has 16 bits, as an Uno's, unless `wiring.h` has a `board(3.3, 12)`. What is computed between ints has 32, so
  a product that overflows on the robot does not here.

As on an Uno, `analogWrite` on a pin with no PWM is only high or low, one on pins 9 and 10 does nothing while timer 1
counts for an interrupt (CTC), and another prescaler in `TCCR0B` changes the pace of `millis()` and `delay()`.

### An STM32Cube project, as it is

`--fw` also takes an STM32CubeIDE or STM32CubeMX project that uses ST's HAL: the folder with its `.ioc`. As with a
sketch, beside it goes a `wiring.h` that says what is on each pin, and nothing else changes:

```cpp
motor(LEFT, pwm(TIM1, 1), pwm(TIM1, 2));        // a DRV8833: two PWM inputs a motor
motor(RIGHT, pwm(TIM1, 3), pwm(TIM1, 4));
encoder(LEFT, TIM2, 1440);                      // counts for a turn of its wheel; less than 0: it counts back
encoder(RIGHT, TIM4, -1440);
reflective(FL, ADC1, 10, PC4);                  // a phototransistor, its emitter's pin; or sharp(...), digital_ir(...)
mpu6500(SPI1, PA4);
button(PC13);
```

`ratasim starter --fw cubemx` runs [the example](../ratasim/starter/fw/cubemx/Core/Src/main.c), a left wall follower on
an STM32F405, with its control in a timer's interrupt and its ADC by DMA. Copy
[this wiring.h](../ratasim/starter/fw/cube/wiring.h), which lists every device there is, and put your pins in it.

Your files are compiled with the headers of your project's `Drivers/`, and the HAL's functions are the simulator's
([cube.cpp](../ratasim/starter/fw/cube/cube.cpp)): GPIO and EXTI, timers (PWM, encoder mode, their interrupts), ADC
(polled, interrupts, DMA, started by a timer), SPI, I2C, UART, flash, SysTick and the interrupts' priorities. It has been
run on the F1, F3, F4, F7, G0, G4, H7 and L4. If the project has no `Drivers/`, `CUBE_DRIVERS` says where they are.

What is different from the board:

- Of the registers only the GPIOs', the timers' and the cycle counter's (`DWT->CYCCNT`) work. A project that uses the LL
  drivers, or that waits for a flag of its SPI, ADC or UART, waits for good.
- FreeRTOS and ST's USB classes are not there, except `CDC_Transmit_FS`, whose text is printed.
- A call of the HAL and each pass of a loop take some time, the rest of the computation takes none: a control loop too
  slow for its chip is not too slow here.
- The flash is blank at each start.

### When it breaks

If your firmware breaks (a bad pointer, a division by zero, its stack run over) or stays in a loop that never waits,
the run ends with exit code 1 and says where, with no debugger:

```
[   4.31] firmware fault: a bad pointer, in flood (maze.c:88), called from next_move (search.c:41), main (main.c:120)
[   4.31] firmware hung: it runs without waiting (a loop that polls nothing: no time passes for it), in main (main.c:57)
```

### In your repository's CI

`--expect goal` (or `no-touch`, or `clean`: both) makes the run a test: exit code 1 if it does not. On GitHub, each
push of your firmware runs in a maze with this in your repository's `.github/workflows/maze.yml`:

```yaml
name: maze
on: [push, pull_request]
jobs:
  maze:
    runs-on: ubuntu-latest
    timeout-minutes: 15
    steps:
      - uses: actions/checkout@v4
      - uses: actions/setup-python@v5
        with:
          python-version: "3.11"
      - run: sudo apt-get update -q && sudo apt-get install -y -q libegl1 libgl1
      - run: git clone -q --depth 1 https://github.com/JavierIH/ratasim ~/ratasim && pip install -q -e ~/ratasim
      - run: ratasim starter --fw firmware --maze stairs --headless --echo --expect goal --max-s 120
```

`firmware` is your folder with it. With a robot of your own from `ratasim new` in the repository, the last line is
`ratasim ./FOLDER --maze stairs --headless ...`. A simulated minute takes about ten seconds.

### What its sensors see

The sensors are ideal: a distance along each beam, with 0.8 mm of noise and no light model (a sketch's
and an STM32Cube project's are that distance as volts or counts). The time model is the
one most robots here use (see section 2). Your robot's wheels, track, mass, gears and sensors are other than these:
try one with `--set` (`ratasim starter --set WHEEL_RADIUS_MM=12`), and put them all in a copy of the starter that is
yours, with `ratasim new` (section 2).

## 1. Your firmware on a robot that is here

If your robot is one of these, or a fork of one (its firmware changed, the robot the same), point the simulator at
your clone of its makers' repository with `--fw`, and set it beside theirs with `ratasim matrix`
([developers.md](developers.md#your-own-firmware)):

```sh
ratasim zorobot --fw ~/src/my-zorobot --maze apec2026 --run
ratasim matrix out --robots zorobot --fw makers,~/src/my-zorobot
```

Your firmware is built the same way as its makers' (`ratasim/ROBOT/fw/Makefile`, its sources unchanged). What the
simulator needs from it:

- The same file layout as its makers' repository. The Makefile picks its sources by their paths.
- The same functions where the simulated chip wraps or replaces them. Each robot's `fw/` folder has its chip file
  (`zchip.c`, `bchip.c`, ...) with the list at its top, and the Makefile's `WRAPS` lists the functions it wraps.
- The same pins, timers and channels as its makers' board. The chip file simulates their board, not yours.

If your robot differs in its body (another wheel, gear ratio, sensor position or mass), change that in
`ratasim/ROBOT/config.py`. Each robot's `config.py` keeps its measured values (from its makers' CAD, PCB and
firmware) apart from the values that were assumed or fitted. Put your own measurements there and note where each
one comes from. [docs/robots.md](robots.md) says, for each robot, what is modelled and what is still open.

## 2. A robot of your own

```sh
ratasim new ~/src/mybot                          # a copy of the starter: your firmware on hal.h
ratasim new ~/src/mybot --from ukmarsbot         # a copy of another robot, with its simulated chip
ratasim ~/src/mybot --maze stairs                # it runs, as the one it was copied from
```

The folder's name is the robot's. It can be a folder of your robot's own repository: it imports ratasim's shared
parts, so there is no fork of ratasim to keep. Change it piece by piece, running it after each change.

**From the starter**, if your firmware runs, or can run, on `hal.h`. Put your measurements in its `config.py`: its
wheels, track, chassis, mass, gears, encoders and the place and direction of each sensor. Its body, its drawing and
its motors are made from them. What it slides on (`SKIDS_MM`) goes a little over the floor (`SKID_GAP_MM`): its weight
is on its wheels and one pad. A sensor more is a line there and a name in `fw/hal.h`. Your firmware goes in
`fw/example/`, or anywhere else with `--fw`.

**From the robot closest to yours**, by chip and SDK, to run your firmware as it is, with its registers and its SDK's
calls. The simulated chip is the part that takes the most work, and these already exist:

| Your firmware's SDK | Robot to start from | Its simulated chip |
|---|---|---|
| libopencm3 (STM32F1/F4) | NezumiBot (the smallest: 160 lines of chip), Bulebule, ZoroBot3 | `ratasim/opencm3/fakecm3.h` and the robot's `?chip.c` |
| STM32 Cube HAL | KOGUMA-CHAN Mk3, Ocelli, Ratatron | `kchip.c`, `ochip.c`, `sim_chip.c` (with `include/` stubs of the HAL's headers) |
| Arduino (AVR) | UKMARSBOT, the MMkit, Miniskybot | `uchip.cpp`, `mchip.cpp` on the shared core `ratasim/arduino/` (each robot's `arduino/board.h`: its pins; `arduino/avr/io.h`: its chip's registers); Miniskybot's own |
| Arduino (ESP32) | Gamusino | `gchip.cpp` |
| mbed | KERISE v1 | `kchip.cpp`, `mbed.h`, `rtos.h` |
| Your own board layer (BSP) | Fujin | `fbsp.cpp`: its board's functions on the simulator |
| dsPIC registers | Perenquén | `pchip.c` |

The copy runs its makers' firmware until you give it yours, a folder laid out as theirs (`--fw`), or change its
`fw/Makefile`. The copied files keep their authors' licences ([licenses.md](licenses.md)): ratasim's are GPL v3 or
later, and the meshes in `assets/` their makers'. What is in each file:

- `__init__.py`: what it is, for the rest of ratasim (`ratasim/registry.py` describes every field):

  ```python
  ROBOT = dict(
      name='YourBot', maker='you', chip='STM32F411 · 4 IR · gyro',    # the HUD
      about='YourBot in a maze',                                       # its line in `ratasim help`
      modes=[('ratasim yourbot', 'its search'), ('ratasim yourbot --run', 'search, then a speed run')],
      dirs={'YOURBOT_DIR': ''},                                        # config.py reads its firmware's folder there: --fw
      matrix=[('search', [], 300, True)],                              # ratasim matrix's runs: name, options,
                                                                       # seconds, whether it takes --seed
      check=dict(args=[], short_s=10, reference_s=30, started='started'),   # tests/robots.py, tests/reference.py
  )
  ```

- `config.py`: the robot's numbers. Its wheels, gears, motors, mass and inertia, sensors (positions, angles, their
  response to distance), and its makers' start sequence as data (`start()`, steps for `ratasim/start.py`: `lift`,
  `hand`, `press`, `put_down`, `wait`, `say`, ...). Keep the measured values apart from the assumed ones.
  Name them as in [Its numbers](#its-numbers-names-and-units) below.
- `model.py`: its MuJoCo scene, made of the maze (`ratasim/model.py`) and its body. Its body is either boxes and
  cylinders from `config.py`, or meshes from its CAD, made with `ratasim/meshes.py`: STEP files through gmsh
  (`ratasim/fujin/cad.py`), STL files (`ratasim/miniskybot/cad.py`), or its PCB from KiCad (`ratasim/kicad_pcb.py`).
- `fw/`: its Makefile, which builds the firmware's sources unchanged plus its chip file into a shared library
  (`-Dmain=firmware_main`, `-fPIC -shared`, `-Wl,-Bsymbolic`). `make` is given `RATASIM`, the folder of ratasim's
  package, for its shared parts (`-I$(RATASIM)/opencm3`, `-I$(RATASIM)/chip`). The chip file includes
  `ratasim/chip/core.h`, the core every robot's chip shares. It runs `main()` in a `ucontext` coroutine
  (`core_boot`). The firmware gives back control whenever it waits: its delays (`core_wait_ms`) and its polling of
  the clock (`core_poll`). The chip file calls its timer interrupts once per simulated millisecond
  (`core_isr`, then `core_resume`); `nezumibot/fw/nchip.c` is the shortest example. A chip whose work should
  take time runs by its own clock in nanoseconds instead (`core_prepare`, `core_run_until`, `core_yield_if_due`), as
  `fujin/fw/fchip.cpp` and `futura/fw/fchip.c` do. A reset or the end of `main()` calls `core_halt(why)`,
  and Python reads why; a crash or a loop that never waits is caught (`ratasim/chip/guard.h`, which `core.h`
  includes) and `FirmwareLib.why()` gives its function and line (build it with `-g`). Its serial output goes through `core_tx_put`/`core_printf` and Python takes it with
  `core_tx_take`. The chip file adds what the firmware reads and writes on the chip: PWM, encoders, ADC, GPIO.
  Python drives it through a few `xsim_*` functions. The top of `core.h` shows the pattern.
- `robot.py`: the robot (its classes `...Robot` and `...Firmware`). It builds the library (`fwlib.make`), boots it (`fwlib.FirmwareLib`), and each millisecond
  passes the sensors' readings in, runs 1 ms of firmware, and turns its PWM into motor torques for MuJoCo. It must
  follow `ratasim/contract.py`: `step()`, `pose()`, `crashed()`, `press()`, `cover()`, `lift()` and, if its start
  needs them, `put_down()`, `send()`, `set_switches()`. `ratasim/body.py` (`MazeBody`) already has most of these: its
  `_load(maze, xml)` finds the robot's parts in its scene by their names, `_look(t)` puts its sensors where they are
  now, `hits` casts their rays and `_step()` moves the physics (`ratasim/starter/robot.py` is the shortest example).
- `run.py`: its command line, built on `ratasim/runner.Runner`. The runner adds the options every robot has
  (`--maze`, `--headless`, `--record`, `--trace`, `--seed`, `--console`, ...).

Its modules import ratasim's by name (`from ratasim.runner import Runner`, `from ratasim.fwlib import make`) and
its own relatively (`from . import config`). Its folder stands for it in every command that takes a robot:

```sh
ratasim ~/src/yourbot --maze apec2026
ratasim matrix out --robots zorobot,~/src/yourbot
ratasim bench ~/src/yourbot step
```

To call it by its name alone (`ratasim yourbot`), and have it in `ratasim help`, put its folder in the environment
variable `RATASIM_ROBOTS` (several: separated by `:`), or, if it is a Python package you install (`pip install -e .`),
an entry point in its `pyproject.toml`:

```toml
[project.entry-points."ratasim.robots"]
yourbot = "yourbot"
```

`ratasim yourbot --help` shows its modes, the HUD shows its name, `ratasim matrix` runs its matrix, and the tests check
it:

```sh
RATASIM_ROBOTS=~/src/yourbot python tests/robots.py yourbot     # built, started, out of its start cell
ratasim ~/src/yourbot --headless --max-s 120 --expect goal --json run.json   # its CI
```

`tests/robots.py` checks it against `ratasim/contract.py` first: what the simulator's shared parts use of a robot.

To add it to this repository instead, put it in `ratasim/yourbot/` (its firmware as a submodule in `external/`, in
its ROBOT's `needs`), its job in `.github/workflows/ci.yml`, its line in the README's grid and its section in
[docs/robots.md](robots.md); `ratasim/scenes/common.py` only if it is to appear in the scenes. `python tests/quick.py`
says what is missing.

## Its numbers: names and units

Use these names in a new robot's `config.py`: SI units for the motor, mm for lengths. The shared code reads them
(`ratasim/motor.py`, the runner, the HUD). Older robots here use other names in places, such as KERISE's and Fujin's
`MOTOR_KT`: a constant at the wheel, for motors with no gears.

| Name | Unit | What |
|---|---|---|
| `WHEEL_RADIUS_MM` | mm | the tyre's radius, as its firmware counts it |
| `TIRE_FRICTION` | - | sliding friction, tyre on the floor |
| `MASS_KG`, `COM_MM` | kg, mm | its mass, its centre of mass in its own frame |
| `GEAR` | - | motor turns per wheel turn |
| `GEAR_EFFICIENCY` | - | 0..1 |
| `MOTOR_KE` | V s/rad (= N m/A) | back-EMF and torque constant, at the motor's shaft |
| `MOTOR_R_OHM` | ohm | winding resistance (with its driver's, if known) |
| `MOTOR_FRICTION_NM` | N m | the friction at its shaft: `MOTOR_KE` times its no-load current |
| `MOTOR_ROTOR_INERTIA` | kg m^2 | the rotor's |
| `BATTERY_V` | V | the voltage its driver gives at full duty |
| `IR_SENSORS` | mm, deg | each sensor's position and direction (deg from +x, counter-clockwise) |
| `IR_NOISE_MM` | mm | a reading's noise (one sigma) |

The motor is `ratasim.motor.DCMotor(ke=MOTOR_KE, r_ohm=MOTOR_R_OHM, gear=GEAR, efficiency=GEAR_EFFICIENCY,
friction_nm=MOTOR_FRICTION_NM)`, and its `torque(duty, volts, w_wheel)` goes into MuJoCo's actuator at the wheel.
Next to each value, say where it comes from: measured, from the maker's CAD or datasheet, or fitted, and to what.

## Checking it against the real robot

A simulated robot that reaches the goal is not yet a faithful one. Its makers tuned the firmware on the real robot,
so a faithful simulation ends its turns where the real robot does. Some ways to check:

- `ratasim yourbot --trace run.npz` and `ratasim turns run.npz`: how far off the ideal line each turn ends.
- `ratasim matrix out --robots yourbot --mazes ...`: its runs in many mazes. A change that helps in one maze only is
  a fit to that maze.
- `--seed N`: its sensors' noise, to see how close to the edge a run is. `ratasim sweep out yourbot --vary
  TIRE_FRICTION=0.6,0.8,1.0 --seeds 5 --maze ...`: many runs with values changed and seeds, in parallel, as a table.
- `ratasim bench yourbot step|spin|ir`: its motors and sensors alone, with no maze and no firmware, as CSV. Run the
  same tests on the real robot: both motors at a duty for a second (`--air`: held up), spinning in place, and facing
  a wall from 10 to 300 mm. Then compare top speed, time constant, current and readings. It works for robots whose
  motors `ratasim/motor.py` models (a `MOTOR` in its `robot.py`): all here but Gamusino, the MMkit, Miniskybot and
  Ratatron. `ratasim fit yourbot step real.csv --column speed_mm_s --params
  MOTOR_R_OHM,GEAR_EFFICIENCY` runs the bench again and again to fit those values to the real robot's log of the same
  test. It prints the best values as `--set` options. For the motors, a duty your tyres hold, or `--air`: slipping
  wheels measure the tyres. Check them in mazes before you write them into `config.py`.
- `--set NAME=VALUE`: try a value (`MOTOR_R_OHM`, `TIRE_FRICTION` ...) on a run or a bench without editing
  `config.py`. `--trace` and `ratasim trace run.npz run.csv`: its motors, wheels, gyro, IR and, where its robot class
  gives them (`signals()`), its firmware's inputs and outputs, every 10 ms, beside your robot's own log.
- The real robot's logs, put next to the simulated robot's (its firmware prints the same lines in both):
  `ratasim plot sim.txt real.txt` draws the two on the same axes, or a log beside a `--trace`. Fit the
  unmeasured values (tyre friction, the motors' constants, the sensors' response) to those logs rather than to
  whether the run succeeds. [docs/simulator.md](simulator.md) describes how this was done for Ratatron.

A robot that fails in the simulator but not on the real track points to a gap in the simulator. Write down what was
measured, what was assumed and what is still open in its section of [docs/robots.md](robots.md), as the other
robots' sections do.
