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
SOURCE_DIRS = ('common', 'families', 'interfaces', 'chassis_loop',
               'command', 'actuator', 'odometry')
headers = sorted(path for directory in SOURCE_DIRS
                 for path in (ROOT / directory).rglob('*.hpp'))
for path in headers:
    relative = path.relative_to(ROOT)
    source = f'#include <{relative.as_posix()}>\n'
    subprocess.run(compiler + flags + ['-fsyntax-only', '-'], input=source,
                   text=True, check=True)
    shared_contract = (
        'shared' in relative.parts
        and (path.name in {'feedback.hpp', 'request.hpp'}
             or path.name.endswith('_status.hpp'))
    )
    contract_header = (
        'contracts' in relative.parts
        or (relative.parts[0] == 'common'
            and not path.name.startswith('check_'))
        or shared_contract
    )
    pure_math = (path.name in {'kinematics.hpp', 'kinematics_interface.hpp', 'jacobian.hpp'}
                 or 'kinematics' in relative.parts)
    if pure_math or path == ROOT / 'interfaces/kinematics_solver_interface.hpp' or contract_header:
        deps = subprocess.check_output(compiler + flags + ['-MM', '-'], input=source, text=True)
        forbidden = ['/check/', '/check_', '/solve/', '/kinematics_solver.hpp',
                     '/actuator/', '/chassis_loop/']
        if contract_header:
            forbidden += ['/kinematics.hpp', '/kinematics_interface.hpp']
        if pure_math or contract_header:
            forbidden += ['/kinematics_solver_interface.hpp']
        if pure_math:
            forbidden += ['/solver/']
        if relative.parts[0] == 'common':
            forbidden += ['/families/']
        if shared_contract:
            forbidden += ['/models/']
        if relative.parts[0] == 'interfaces':
            forbidden += ['/families/', '/odometry/', '/command/']
        if any(name in deps for name in forbidden):
            raise SystemExit(f'Unrelated implementation dependency in {path.relative_to(ROOT)}')
print(f'{len(headers)} standalone headers passed; contracts, pure math and ControllerCore dependencies isolated')
