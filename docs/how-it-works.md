# How ratasim works, and what it does not model

What a run is made of, for anyone who wants to know how far to trust it with their own robot. Each robot's own
models, values and open problems are in [robots.md](robots.md). Ratatron's own studies (its IR curves, its slip)
are in [simulator.md](simulator.md).

## A run, millisecond by millisecond

- **The firmware is the makers' code, unchanged.** It is compiled for the PC into a shared library together with a
  simulated chip (`ratasim/ROBOT/fw/`, with `-Dmain=firmware_main`). The library replaces what the code touches on
  the chip: timers, PWM, encoder counters, ADC and DMA, GPIO, UART, flash. A function that only makes sense on the
  real chip is wrapped (`--wrap`) or replaced by the simulated chip's.
- **`main()` runs in a coroutine** (`ucontext`). It gives control back to the simulator whenever it waits: a delay,
  or a loop polling the clock or a flag. Every simulated millisecond the chip calls the firmware's timer interrupts
  (SysTick, its control loop) and then lets `main()` run until it waits again. Every robot's chip shares this core
  (`ratasim/chip/core.h`). Fujin and Futura use its other time model: their calls cost nanoseconds on their chip's
  own clock, and they yield wherever that clock passes the simulator's.
- **A firmware that breaks ends the run, not the simulator** (`ratasim/chip/guard.h`): a bad pointer, a stack run
  over, or a loop that computes for 10 s without waiting. The run says which, in what function and line, and exits 1.
  The PC is stricter than a microcontroller in some of these: reading address 0 or dividing by zero goes unnoticed on
  many chips, and faults here. The other way round, each firmware has at least 512 KiB of stack here, far more than on its chip.
- **The physics is MuJoCo.** Steps are 0.5 ms (two per firmware millisecond), with the `implicitfast` integrator,
  elliptic friction cones, `impratio` 10 and 4 no-slip iterations. The maze is boxes: walls 12 mm thick and 50 mm
  high, 180 mm cells, a black floor. The robot is its makers' CAD where it exists (STEP, STL or KiCad), and its
  mass, centre of mass and inertia come from it or from its config.
- **Each millisecond the robot's Python class** (`robot.py`):
  1. reads the sensors from the model and passes them into the chip (ADC counts, encoder counts, gyro registers);
  2. runs 1 ms of firmware;
  3. turns the PWM duty and direction pins into motor torques: a DC motor with resistance and back-EMF behind its
     driver, through its gears (steppers for the MMkit, hobby servos for Miniskybot);
  4. steps the physics.
- **Its makers' start is played as data** (`ratasim/start.py`): held in the air, a hand at a sensor, a button,
  switches, a start module's remote, put down in the start cell. This is the same sequence they use with the real
  robot.

The run is deterministic: the same command gives the same run, bit for bit, on one machine
(`tests/reference.py`). `--seed` changes only the noise.

## The sensors

- **IR wall sensors:** rays cast from each sensor's position on the PCB (`ratasim/rays/rays.c`: MuJoCo's lengths, bit
  for bit, looking only at the walls a ray can reach). In the shared model (`ratasim/ir.py`:
  ZoroBot3, KOGUMA, Fujin, Ocelli, the MMkit), each sensor is a spot drawn as a fan of rays weighted by a Gaussian.
  Each ray's light is the sensor's calibration at that distance times the cosine of its incidence on the wall
  (Lambert). A wall's end crossing the spot therefore changes the reading smoothly, as a real spot does. Other robots
  have older models (fewer rays, their own calibration), described in their sections of robots.md. Ambient light,
  the emitter's warm-up, crosstalk between sensors and the floor's reflection are not modelled, except where a
  robot's calibration includes them.
- **Encoders:** counts from the wheel joints' angles, at the real resolution and gear ratio.
- **Gyro:** the body's yaw rate, with white noise and a fixed bias where the robot has one (the values are in each
  config). It has no temperature drift and no scale error.
- **Buttons, switches, LEDs, displays, buzzers:** as the firmware drives them. LEDs and displays show in the HUD.

## The physics of the floor

- **Tyres:** MuJoCo contacts, with friction stiffened so that a tyre holds until its grip runs out. Turning slip
  (`ratasim/tyre.py`: the slip angle in proportion to the centripetal force) is implemented but switched off for
  every robot at present.
- **Tyre sink:** MuJoCo's soft contact sinks a tyre into the floor by a fraction of a millimetre, so its rolling
  radius is that much smaller than its firmware's and its encoders count that much more than it travels (a stepper
  robot travels that much less). It is corrected only for Bulebule (`TIRE_SINK`). Measured (2026-12-18, each robot's
  usual run; the median while it moves):

  | Robot | Sink | Over its radius |
  |---|---|---|
  | ZoroBot3, speed run with its fan | 0.18 mm | 1.45% |
  | MMkit (steppers: it travels less) | 0.13 mm | 0.84% |
  | KERISE v1 | 0.10 mm | 0.85% |
  | KOGUMA, with its fan / without | 0.078 / 0.022 mm | 0.67% / 0.19% |
  | Ocelli | 0.042 mm | 0.64% |
  | Gamusino | 0.059 mm | 0.59% |
  | Perenquén | 0.067 mm | 0.53% |
  | Ratatron | 0.073 mm | 0.51% |
  | Futura | 0.076 mm | 0.45% |
  | UKMARSBOT | 0.066 mm | 0.40% |
  | ZoroBot3, search (no fan) | 0.044 mm | 0.35% |
  | Fujin, with its fan / without | 0.018 / 0.010 mm | 0.14% / 0.08% |
  | NezumiBot, Miniskybot | under 0.01 mm | under 0.1% |
  | Bulebule (corrected) | 0.048 mm | within 0.1% |

  A real rubber tyre also compresses under its load. Whether a robot's firmware radius was measured with callipers
  or calibrated by driving it (and so already includes the real tyre's compression) decides whether this is a gap
  in the simulator; for most robots that is not known. Correcting it was tried for ZoroBot3 with its fan: each tyre
  sinks 0.054 mm per newton, so its radius grew with its fan's downforce. Its runs on known mazes then reached the
  goal less often: 23 of 50 against 32 of 50 (five speeds, five mazes, two seeds). It lost its medium run in
  oshwdem2026. Its firmware works better with the sink, so it stays uncorrected.
- **Fans:** a downforce on the body, from the fan's measured or assumed force. Fan airflow is not modelled.
- **Wall touches** are contacts with the robot's collision hulls: the run prints them (`touches ...`) and the robot
  is pushed back by the wall, as in reality.

## What is not modelled

Software and timing:
- Computation takes no simulated time. A control loop that would overrun its period on the real chip does not
  overrun here.
- Interrupt priorities and preemption are not modelled: the timer interrupts run between pieces of `main()`, never
  inside them.
- DMA and ADC conversions finish instantly.

Electrical:
- Battery sag is modelled only for KOGUMA. Elsewhere the voltage is constant and there is no current limit.
- Motor drivers have no dead time, and PWM is averaged over the millisecond.
- Electrical noise on the sensors is not modelled.

The robot and the maze:
- The robot's body is rigid: there is no chassis flex and no backlash in the gears.
- The floor is flat: no dust, no joints between panels, no varying grip.
- The walls are perfect: they do not lean, their joints have no gaps, and their reflectivity is uniform.

Several of these are known to matter at the limit, and robots.md says where. A run that fails in the simulator but
not on the real robot, or the other way round, points to a gap in the simulator. Check it against the real robot's
logs before changing the firmware.

## Measured, assumed, fitted

Each robot's `config.py` keeps its values in three kinds:
- **measured:** from its makers' CAD, PCB, firmware, datasheets or logs;
- **assumed:** typical values with no measurement behind them;
- **fitted:** chosen so that the simulated robot matches something the real robot did.

Fitted values are fitted to the makers' measurements wherever there are any, and are checked across several mazes
(`ratasim matrix`). A value fitted only to make a run succeed would hide a problem in the firmware.
[robots.md](robots.md) says, for each robot, what is still open.
