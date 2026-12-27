#!/usr/bin/env python3
"""Copy the printed chassis' sizes from cad/params.py to the firmware and ROS.

    python3 scripts/robot_sizes.py           # after changing cad/params.py
    python3 scripts/robot_sizes.py --check   # are the copies up to date? CI runs this

The firmware is C, and ROS runs in a container that only sees ws/, so neither can read
cad/params.py. The copies are in git, so nobody needs this script to build either of them.
"""
import ast
import runpy
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parent.parent
PARAMS = ROOT / 'cad/params.py'
CHASSIS = ROOT / 'cad/designs/chassis.py'
HEADER = ROOT / 'firmware/main/chassis_printed.h'
MODULE = ROOT / 'ws/src/robot_bringup/robot_bringup/printed_chassis.py'

SIZES = ('wheel_diameter', 'track_width', 'wheel_base')           # what the firmware needs
CAD_SIZES = SIZES + ('wheel_width',)                              # what the chassis is built from
TRANSFORMS = (('base_link', 'base_footprint', None),              # name, parent frame, its position
              ('lidar', 'base_link', 'base_link'),
              ('imu', 'base_link', 'base_link'))
CHILD = {'base_link': 'base_link', 'lidar': 'laser_frame', 'imu': 'imu_frame'}


def header(p):
    sizes = {name: p['measured'].get(name, p[name]) for name in SIZES}
    lines = [f'#define {name.upper() + "_MM":<18} {float(value):g}' for name, value in sizes.items()]
    return ('// The printed chassis. Written by scripts/robot_sizes.py: change cad/params.py instead.\n'
            '#pragma once\n\n' + '\n'.join(lines) + '\n')


def module(p):
    rows = []
    for name, parent, origin in TRANSFORMS:
        at, base = p[name], p[origin] if origin else (0, 0, 0)
        value = None if at is None or base is None else tuple(round((a - b) / 1000, 6) for a, b in zip(at, base))
        rows.append(f"    ('{parent}', '{CHILD[name]}'): {value},")
    return ('"""Where the sensors sit on the printed chassis, in metres.\n\n'
            'Written by scripts/robot_sizes.py: change cad/params.py instead.\n"""\n'
            'TRANSFORMS = {\n' + '\n'.join(rows) + '\n}\n')


def problems(p):
    """What is wrong with cad/params.py itself, or with how the chassis uses it."""
    for name in CAD_SIZES:
        if not 10 <= p[name] <= 300:
            yield f'cad/params.py: {name} = {p[name]} looks wrong: use millimetres'
    for name, value in p['measured'].items():
        if name not in SIZES:
            yield f'cad/params.py: measured has {name!r}; it can have ' + ', '.join(SIZES)
        elif abs(value - p[name]) > 5:
            yield f'cad/params.py: {name} is {p[name]} by design but {value} measured. Is that right? Then change the design'
    for name, _, _ in TRANSFORMS:
        if p[name] is not None and len(p[name]) != 3:
            yield f'cad/params.py: {name} needs three numbers: (forward, left, up)'
    # A size typed over in the design would leave the software with the old one.
    tree = ast.parse(CHASSIS.read_text(encoding='utf-8'))
    imported = {a.name for n in tree.body if isinstance(n, ast.ImportFrom) and n.module == 'params' for a in n.names}
    used = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Load)}
    redefined = {n.id for n in ast.walk(tree) if isinstance(n, ast.Name) and isinstance(n.ctx, ast.Store)}
    for name in CAD_SIZES:
        if name not in imported & used or name in redefined:
            yield f'cad/designs/chassis.py no longer takes {name} from params.py, so the CAD and the software can differ'


def main():
    p = runpy.run_path(str(PARAMS))
    wrong = list(problems(p))
    if not wrong:
        for path, text in ((HEADER, header(p)), (MODULE, module(p))):
            if path.exists() and path.read_text(encoding='utf-8') == text:
                continue
            if '--check' in sys.argv[1:]:
                wrong.append(f"{path.relative_to(ROOT)} doesn't match cad/params.py. Run: python3 scripts/robot_sizes.py")
            else:
                path.write_text(text, encoding='utf-8', newline='\n')
                print(f'Wrote {path.relative_to(ROOT)}')
    for line in wrong:
        print(line, file=sys.stderr)
    if not wrong:
        print('The CAD, the firmware and ROS have the same sizes for the printed chassis.')
    return 1 if wrong else 0


if __name__ == '__main__':
    sys.exit(main())
