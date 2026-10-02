#!/usr/bin/env python3
"""Check standalone headers and one-way computational dependencies."""

import os
import shlex
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
compiler = shlex.split(os.environ.get('CXX', 'c++'))
flags = ['-std=c++17', '-Wall', '-Wextra', '-Werror', '-fno-exceptions', '-fno-rtti',
         '-I', str(ROOT), '-I', str(ROOT / 'third_party/ctlkit/inc'), '-x', 'c++']
SOURCE_DIRS = ('contracts', 'check', 'families', 'control', 'chassis_loop',
               'command', 'actuator', 'odometry')
headers = sorted(path for directory in SOURCE_DIRS
                 for path in (ROOT / directory).rglob('*.hpp'))
for path in headers:
    source = f'#include <{path.relative_to(ROOT).as_posix()}>\n'
    subprocess.run(compiler + flags + ['-fsyntax-only', '-'], input=source,
                   text=True, check=True)
    if path.name == 'kinematic.hpp' or path == ROOT / 'control/controller_core.hpp' \
            or 'contracts' in path.parts:
        deps = subprocess.check_output(compiler + flags + ['-MM', '-'], input=source, text=True)
        forbidden = ['/check/', '/solve/', '/solver.hpp', '/actuator/', '/chassis_loop/']
        if 'controller_core.hpp' in str(path):
            forbidden += ['/families/', '/odometry/', '/command/']
        if any(name in deps for name in forbidden):
            raise SystemExit(f'Unrelated implementation dependency in {path.relative_to(ROOT)}')
print(f'{len(headers)} standalone headers passed; contracts, pure math and ControllerCore dependencies isolated')
