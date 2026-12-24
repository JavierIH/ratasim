"""An STM32CubeIDE or CubeMX project made ready to build for the simulator: ../Makefile runs it before each build.

    python3 cube.py PROJECT OUT

Finds in PROJECT its chip, its Drivers (only their headers are used: its families' types and constants), its own
sources and its wiring.h, and writes in OUT:

- project.mk: its sources, its headers' folders and its chip's defines, for the Makefile;
- stm32f405xx.h (its chip's name) and stm32f4xx.h: its device's headers, its peripherals' addresses changed to variables
  of the simulator's, and its GPIOs' BSRR so that two writes one after the other are two (cube_bsrr);
- vectors.c: its interrupts' handlers by number, from its device header's IRQn_Type, and which are its timers', its
  ADCs' and its pins'.

Prints nothing if all is there; or what is missing, and exits 1.
"""
import fnmatch
import glob
import os
import re
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
RATASIM = os.environ.get('RATASIM') or os.path.join(HERE, '..', '..', '..')
OCELLI = 'external/ocelli'

# What a project has that is not built here: its libraries' and what only its ARM build needs.
SKIP_DIRS = re.compile(r'/(\.[^/]*|Middlewares|USB_DEVICE|USB_HOST|Debug|Release|build|cmake-build[^/]*|'
                       r'tests?|examples?|Drivers/(CMSIS|STM32[^/]*_HAL_Driver))/', re.I)
SKIP_FILES = re.compile(r'(system_stm32\w*|syscalls|sysmem|SEGGER_RTT_Syscalls\w*|\w*_hal_timebase_tim)\.c$')
SAYS_CHIP = ('.cproject', 'Makefile', 'CMakeLists.txt', 'cmake/**/*.cmake', 'cmake/**/CMakeLists.txt', '*.uvprojx',
             '*.ewp', 'platformio.ini', '*.ioc')


class Missing(Exception):
    pass


def read(path):
    with open(path, encoding='utf-8', errors='replace') as f:
        return f.read()


def write(path, text):
    """Only if it is other: make goes by its time."""
    if not os.path.exists(path) or read(path) != text:
        with open(path, 'w', encoding='utf-8') as f:
            f.write(text)


def drivers(project):
    """Its Drivers folder: its own, or the one CUBE_DRIVERS says, or a copy of its family's here, STM32CubeMX's."""
    def good(d):
        return bool(glob.glob(os.path.join(d, 'STM32*_HAL_Driver', 'Inc')))
    own = os.path.join(project, 'Drivers')
    if good(own):
        return own
    family = re.search(r'STM32([A-Z]\d)', ' '.join(read(f) for f in glob.glob(os.path.join(project, '*.ioc'))))
    family = family.group(1) if family else ''
    others = [os.environ.get('CUBE_DRIVERS', '')]
    if family == 'F4':          # Ocelli's, for ../cubemx
        others.append(os.path.join(RATASIM, '..', OCELLI, 'program', 'mouse_program', 'Drivers'))
    if family:
        own = os.path.expanduser(f'~/STM32Cube/Repository/STM32Cube_FW_{family}*/Drivers')
        others += sorted(glob.glob(own), reverse=True)
    for d in filter(None, others):
        if good(d):
            return os.path.abspath(d)
    if os.path.basename(project) == 'cubemx' and family == 'F4':
        raise Missing(f"this example takes its chip's headers from Ocelli's repository: git submodule update --init {OCELLI}")
    raise Missing(f'{project}: no Drivers/STM32{family or "xx"}xx_HAL_Driver: its headers have its chip\'s types and '
                  'constants. Generate the code again with STM32CubeMX ("Copy only the necessary library files"), or '
                  'say where they are: CUBE_DRIVERS=~/STM32Cube/Repository/STM32Cube_FW_.../Drivers')


FLASH = '468BCDEFGHI'       # the letter of its flash's size in a part's name, from the smallest


def chip(project, include, family):
    """Its device's name as its family's header has them (STM32F405xx): the one its project's files say."""
    names = re.findall(r'defined\s*\(\s*(STM32\w+)\s*\)', read(os.path.join(include, family)))
    names = [n for n in dict.fromkeys(names) if os.path.exists(os.path.join(include, n.lower() + '.h'))]
    said = ' '.join(read(f) for name in SAYS_CHIP for f in glob.glob(os.path.join(project, name), recursive=True))
    for name in re.findall(r'\bSTM32\w+', said):
        if name in names:
            return name
    for part in re.findall(r'\bSTM32[A-Z]\w{5,}', said):      # an .ioc alone: STM32F103C8Tx, of STM32F103xB
        like = [n for n in names if part[:9] == n[:9] and n[9] in ('x', part[9])]
        size = FLASH.find(part[10].upper())
        like = [n for n in like if n[10] == 'x' or FLASH.find(n[10]) >= size >= 0]
        if like:
            return min(like, key=lambda n: (n[9] == 'x', FLASH.find(n[10])))
    raise Missing(f'{project}: its chip is in none of its files ({", ".join(SAYS_CHIP[:3])}, its .ioc). '
                  f'The headers in {include} are for {", ".join(names)}')


PERIPHERALS = re.compile(r'^(#define\s+\w+BASE\w*\s+)\(?\s*(0x[45][0-9A-Fa-f]{7})U?L?\s*\)?', re.M)


def device_header(text):
    """Its registers in memory of the simulator's (cube.cpp: cube_periph): what is at 0x40000000 to 0x5FFFFFFF."""
    def here(m):
        return f'{m.group(1)}((uintptr_t)cube_periph + 0x{int(m.group(2), 16) - 0x40000000:X}UL)'
    text = PERIPHERALS.sub(here, text)
    text = re.sub(r'^(#define\s+UID_BASE\s+)\S+', r'\1((uintptr_t)cube_uid)', text, flags=re.M)
    text = re.sub(r'\b(BSRR|BRR);', r'\1_[1];', text)
    brr = re.search(r'\bBSRR_\[1\];[^{}]*\bBRR_\[1\];[^{}]*\}\s*GPIO_TypeDef', text)
    return ('#include <stdint.h>\n#ifdef __cplusplus\nextern "C" {\n#endif\n'
            'extern unsigned char cube_periph[], cube_uid[];\n#ifdef __cplusplus\n}\n#endif\n' + text +
            '\n#undef BSRR\n#undef BRR\n#define BSRR BSRR_[cube_bsrr()]\n#define BRR BRR_[cube_bsrr()]\n' +
            ('#define CUBE_GPIO_BRR\n' if brr else ''))


def interrupts(text):
    """[(number, name)]: IRQn_Type's, 'TIM6_DAC' for TIM6_DAC_IRQn; not its core's (negative)."""
    return [(int(n), name) for name, n in re.findall(r'^\s*(\w+)_IRQn\s*=\s*(\d+)', text, re.M)]


def vectors(irqs):
    """Its handlers by number, and the numbers of its timers' (update, compare), its ADCs' and its pins'."""
    def timer(k, kind):
        for n, name in irqs:
            _, mine, rest = f'_{name}_'.partition(f'_TIM{k}_')
            kinds = re.findall(r'UP|CC|BRK|TRG|COM', rest.split('TIM')[0])
            if mine and (not kinds or kind in kinds):       # TIM1_UP_TIM10: TIM1's update, all of TIM10's
                return n
        return -1

    def pin(k):
        for n, name in irqs:
            m = re.match(r'EXTI(\d+)(?:_(\d+))?', name)
            if m and min(int(v) for v in m.groups() if v) <= k <= max(int(v) for v in m.groups() if v):
                return n
        return -1

    def adc(k):
        for n, name in irqs:
            parts = name.split('_')
            if parts[0] in ('ADC', f'ADC{k}') or (parts[0].startswith('ADC') and str(k) in parts[1:]):
                return n
        return -1

    top = max(n for n, _ in irqs) + 1
    one = {n: name for n, name in reversed(irqs)}
    out = ['// Its interrupts, from its device header (cube.py).', '#include <stddef.h>']
    out += [f'extern void {name}_IRQHandler(void) __attribute__((weak));' for name in one.values()]
    out += [f'const int cube_irqs = {top};', f'void (*const cube_vectors[{top}])(void) = {{']
    out += [f'  [{n}] = {name}_IRQHandler,' for n, name in one.items()]
    out += ['};', f'const char *const cube_names[{top}] = {{']
    out += [f'  [{n}] = "{name}_IRQHandler",' for n, name in one.items()]
    out += ['};']
    for name, values in (('update', [timer(k, 'UP') for k in range(24)]),
                         ('compare', [timer(k, 'CC') for k in range(24)]),
                         ('pin', [pin(k) for k in range(16)]), ('adc', [adc(k) for k in range(6)])):
        out.append(f'const short cube_{name}_irq[] = {{{", ".join(map(str, values))}}};')
    return '\n'.join(out) + '\n'


def built(project):
    """Whether its own build has a source: a function of its path. By its Makefile's C_SOURCES (CubeMX's), or by its
    .cproject's folders and what they leave out; or any."""
    path = os.path.join(project, 'Makefile')
    if os.path.exists(path):
        lists = re.findall(r'^\w*(?:C|CPP|CXX)_SOURCES\s*\+?=((?:.*\\\r?\n)*.*)', read(path), re.M)
        listed = {os.path.normpath(f) for text in lists for f in text.replace('\\', ' ').split()}
        if listed and not any('$' in f for f in listed):
            return lambda f: f in listed
    path = os.path.join(project, '.cproject')
    entries = re.findall(r'<sourceEntries>(.*?)</sourceEntries>', read(path), re.S) if os.path.exists(path) else []
    entries = [dict(re.findall(r'(\w+)="([^"]*)"', e)) for e in re.findall(r'<entry ([^>]*)', ''.join(entries[:1]))]
    entries = [(e.get('name', ''), [x for x in e.get('excluding', '').split('|') if x]) for e in entries]
    if not entries:
        return lambda f: True

    def inside(f, folder):
        return not folder or f == folder or f.startswith(folder.rstrip('/') + '/')
    return lambda f: any(inside(f, name) and not any(
        inside(os.path.relpath(f, name or '.'), x) or fnmatch.fnmatch(os.path.relpath(f, name or '.'), x) for x in out)
        for name, out in entries)


def files(project):
    has = built(project)
    sources, folders = [], set()
    for d, dirs, names in os.walk(project):
        inside = '/' + os.path.relpath(d, project) + '/'
        if d != project and SKIP_DIRS.search(inside):
            dirs[:] = []
            continue
        dirs[:] = sorted(sub for sub in dirs if not glob.glob(os.path.join(glob.escape(os.path.join(d, sub)), '*.ioc')))
        for name in sorted(names):
            path = os.path.join(d, name)
            if name.endswith(('.c', '.cpp', '.cc', '.cxx')) and not SKIP_FILES.match(name) and \
                    has(os.path.relpath(path, project)):
                sources.append(path)
            elif name.endswith(('.h', '.hpp', '.hh', '.inc')):
                folders.add(d)
    return sources, sorted(folders)


def main(project, out):
    project = os.path.abspath(project)
    os.makedirs(out, exist_ok=True)
    libs = drivers(project)
    hal = glob.glob(os.path.join(libs, 'STM32*_HAL_Driver', 'Inc'))[0]
    family = re.search(r'STM32\w+?(?=_HAL)', hal).group()                          # STM32F4xx
    include = os.path.join(libs, 'CMSIS', 'Device', 'ST', family, 'Include')
    name = chip(project, include, family.lower() + '.h')
    header = os.path.join(include, name.lower() + '.h')
    text = read(header)
    write(os.path.join(out, os.path.basename(header)), device_header(text))
    write(os.path.join(out, family.lower() + '.h'), read(os.path.join(include, family.lower() + '.h')))
    write(os.path.join(out, 'vectors.c'), vectors(interrupts(text)))
    sources, folders = files(project)
    if not any(re.search(r'\bint\s+main\s*\(', read(f)) for f in sources):
        raise Missing(f'{project}: no main() in its sources ({len(sources)} files: its Core/Src?)')
    wiring = [f for f in (os.path.join(project, d, 'wiring.h') for d in ('', 'Core/Inc', 'Inc')) if os.path.exists(f)]
    if not wiring:
        raise Missing(f'{project}: it needs a wiring.h: what is on each pin of its chip. Copy '
                      f'{os.path.join(HERE, "wiring.h")} there, put your pins in it')
    if ' ' in project + libs:
        raise Missing(f"{project}: make takes no spaces in its folders' names")
    write(os.path.join(out, 'project.mk'), '\n'.join([
        f'# {project} (cube.py)', f'WIRING := {wiring[0]}',
        'SRC := ' + ' \\\n  '.join(sources),
        'CUBE_INCLUDE := ' + ' '.join(f'-I{d}' for d in [out, 'cube/include', *folders, hal, f'{hal}/Legacy', include]),
        f'CUBE_DEFINES := -DUSE_HAL_DRIVER -D{name} -DCUBE_{family[:7]} '
        f'-DCUBE_HAL_H=\'"{family.lower()}_hal.h"\'', '']))


if __name__ == '__main__':
    try:
        main(*sys.argv[1:])
    except Missing as e:
        sys.exit(str(e))
