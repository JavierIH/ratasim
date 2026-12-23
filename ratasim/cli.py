"""ratasim: micromouse robots in MuJoCo, each with its own firmware.

{robots}
    ratasim maze-race|drag-race OUT.mp4 [--robots a,b,c]   scenes with any robots (videos)
    ratasim minisumo OUT.mp4 [--robots a,b,c]   a minisumo bout, all at once on one dohyo, then its podium (a video)
    ratasim crash|loop OUT.mp4 [options]   scenes with Ratatron and ZoroBot3 (videos)
    ratasim portraits [DIR]         a square picture of each robot
    ratasim mazes [PATTERN] [--show NAME]   the mazes --maze takes by name (525 classic competition ones)
    ratasim matrix OUT_DIR [--robots a,b] [--mazes a,b]   robots x mazes x their runs: at the goal, times, touches
    ratasim turns TRACE.npz ...     each turn of a --trace run: how far off the ideal line it leaves it
    ratasim trace TRACE.npz [OUT.csv]   a --trace run as a table: pose, motors, wheels, gyro, IR, firmware
    ratasim plot FILE [FILE ...]    a --trace run drawn, or a robot's own log, or two set side by side (a page)
    ratasim bench ROBOT step|spin|ir [--duty D] [--air]   its motors and sensors alone, as CSV
    ratasim fit ROBOT step|spin REAL.csv --params A,B   unmeasured values fitted to a real bench log
    ratasim sweep OUT_DIR ROBOT --vary NAME=a,b [--seeds N]   its runs with its numbers changed, in parallel
    ratasim new FOLDER [--from ROBOT]   a robot of your own in your folder, a working copy to change
    ratasim doctor                  what ratasim needs on this machine, checked
    ratasim help                    this

ratasim ROBOT --help: its modes (explore, race, speeds ...) and its options; no simulation. Every robot also takes
--fw DIR: its firmware from your folder, a clone of its makers' with your changes (ratasim/firmware.py); and
--set NAME=VALUE: one of its config.py's numbers changed for the run (ratasim/overrides.py). The robots are those of
ratasim/registry.py: this repository's and your own, by its folder (ratasim ~/src/mybot; docs/your-robot.md).
"""
import os
import runpy
import sys

from ratasim import firmware, paths, registry

COMMANDS = {     # the robots' are registry.robots(); batch ... real-ir: Ratatron's studies, its maker's tools
                 # (docs/simulator.md), not listed in the help
    'batch': 'ratasim.ratatron.batch',
    'curves': 'ratasim.ratatron.curves',
    'failures': 'ratasim.ratatron.failures',
    'mapdiff': 'ratasim.ratatron.mapdiff',
    'demo': 'ratasim.ratatron.demo_monitor',
    'ir-info': 'ratasim.ratatron.curve_ir_info',
    'real-ir': 'ratasim.ratatron.real_ir_check',
    'crash': 'ratasim.scenes.crash',
    'loop': 'ratasim.scenes.loop',
    'drag-race': 'ratasim.scenes.drag_race',
    'maze-race': 'ratasim.scenes.maze_race',
    'minisumo': 'ratasim.scenes.minisumo',
    'portraits': 'ratasim.scenes.portraits',
    'mazes': 'ratasim.mazes',
    'matrix': 'ratasim.matrix',
    'turns': 'ratasim.turns',
    'trace': 'ratasim.trace',
    'plot': 'ratasim.plot',
    'bench': 'ratasim.bench',
    'fit': 'ratasim.fit',
    'sweep': 'ratasim.sweep',
    'doctor': 'ratasim.doctor',
    'new': 'ratasim.new',
}


def usage():
    """`ratasim help`: every robot (its line, from the registry), then the tools."""
    lines = [f'    ratasim {slug} [options]'.ljust(36) + r.about for slug, r in registry.robots().items()]
    return __doc__.format(robots='\n'.join(lines))


def main(argv=None):
    args = sys.argv[1:] if argv is None else list(argv)
    if not args or args[0] in ('help', '-h', '--help'):
        print(usage())
        return 0
    args = registry.adopt(args)
    robot = registry.get(args[0])
    if args[0] not in COMMANDS and not robot:
        what = f'no robot in {args[0]} (ratasim new makes one in a folder of yours)' if '/' in args[0] else \
            f'no command {args[0]!r} (ratasim help: the robots and scenes)'
        print(f'ratasim: {what}', file=sys.stderr)
        return 2
    args_command = args[0]
    module, name, args = robot.run if robot else COMMANDS[args[0]], 'ratasim ' + args[0], args[1:]
    if robot:
        args, folder = firmware.split(args)
        if folder is not None:
            firmware.use(robot, folder)
        firmware.USED = firmware.folder(robot)
        if firmware.USED:
            print(f'its firmware: {firmware.describe(firmware.USED)}')
    asked = '-h' in args or '--help' in args
    if asked:
        from ratasim import modes
        block = modes.text(args_command)
        if block:
            print(block)
    message = paths.require(args_command, ask=not asked)
    if message and asked and robot:
        print(f'its other options, once its firmware is here: {message}')
        return 0
    if message:
        print('ratasim: ' + message, file=sys.stderr)
        return 1
    if robot:
        from ratasim import overrides
        args, sets = overrides.split(args)
        overrides.apply(robot.module, sets)
    sys.argv = [name] + args
    try:
        runpy.run_module(module, run_name='__main__')     # sys.argv[0] stays the command's name (argparse prog)
        sys.stdout.flush()
    except BrokenPipeError:         # what read it has gone (| head)
        os.dup2(os.open(os.devnull, os.O_WRONLY), sys.stdout.fileno())
        return 1
    except FileNotFoundError as e:
        if not firmware.USED or not str(e.filename).startswith(os.path.join(firmware.USED, '')):
            raise
        print(f"ratasim: {firmware.USED} has no {os.path.relpath(e.filename, firmware.USED)}: is it a clone of its "
              "makers' repository, the whole of it?", file=sys.stderr)
        return 1
    except KeyboardInterrupt:       # a tool's (a run ends by itself: ratasim/runner.py)
        print('\nratasim: stopped (Ctrl-C)', file=sys.stderr)
        return 130
    return 0
