#!/usr/bin/env python3
"""Check standalone headers and one-way computational dependencies."""

import argparse
import json
import os
import shlex
import subprocess
import tempfile
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
compiler = shlex.split(os.environ.get('CXX', 'c++'))
flags = ['-std=c++17', '-Wall', '-Wextra', '-Werror', '-fno-exceptions', '-fno-rtti',
         '-I', str(ROOT), '-x', 'c++']
SOURCE_DIRS = ('common', 'families', 'interfaces', 'chassis_loop',
               'command', 'actuator', 'odometry')
headers = sorted(path for directory in SOURCE_DIRS
                 for path in (ROOT / directory).rglob('*.hpp'))


def check_headers(include_flags):
    for path in headers:
        relative = path.relative_to(ROOT)
        source = f'#include <{relative.as_posix()}>\n'
        header_flags = flags + include_flags
        subprocess.run(compiler + header_flags + ['-fsyntax-only', '-'], input=source,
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
            deps = subprocess.check_output(compiler + header_flags + ['-MM', '-'], input=source, text=True)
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


def check_actuator_dependencies(include_flags):
    # Preserve optional consumption when trajectory stages share one implementation.
    checks = {
        'actuator/axis/velocity/velocity_axis_controller.hpp': (
            '/braking/', '/observation/', '/planning/trapezoid/',
        ),
        'actuator/axis/velocity/braking/trajectory.hpp': (
            '/velocity/velocity_axis_controller.hpp', '/pid/', '/planning/smooth_planner/', '/observation/',
        ),
        'actuator/axis/velocity/braking/trajectory_types.hpp': (
            '/check/', '/check_', '/core/trapezoid.hpp', '/trajectory.hpp',
            '/execute_brake.hpp', '/velocity/velocity_axis_controller.hpp', '/pid/',
        ),
        'actuator/axis/velocity/braking/brake_execution_report.hpp': (
            '/check/', '/check_', '/core/trapezoid.hpp', '/trajectory.hpp',
            '/execute_brake.hpp', '/velocity/velocity_axis_controller.hpp', '/pid/solver/pid_solver.hpp',
        ),
        'actuator/observation/standstill.hpp': (
            '/actuator/axis/', '/pid/', '/planning/',
        ),
        'actuator/observation/standstill_types.hpp': (
            '/actuator/axis/', '/standstill.hpp', '/check/', '/check_',
            '/pid/', '/planning/',
        ),
    }
    for path, forbidden in checks.items():
        source = f'#include <{path}>\n'
        deps = subprocess.check_output(compiler + flags + include_flags + ['-MM', '-'],
                                       input=source, text=True)
        # Upstream include roots may contain pid/..; inspect resolved file paths.
        paths = shlex.split(deps.replace('\\\n', ''))[1:]
        resolved = '\n'.join(str(Path(name).resolve()) for name in paths)
        matches = [name for name in forbidden if name in resolved]
        if matches:
            raise SystemExit(f'Unrelated implementation dependency in {path}: {matches}')
    print('VelocityAxisController, trajectory data/implementation and standstill dependencies isolated')
    # Observation must compile without any ctlkit include path.
    subprocess.run(compiler + flags + ['-fsyntax-only', '-'],
                   input='#include <actuator/observation/standstill.hpp>\n',
                   text=True, check=True)


def check_command_dependencies():
    # Field-frame data stays free of the rotation and checks; neither needs ctlkit.
    checks = {
        'command/field_frame/field_frame_types.hpp': (
            '/check/', '/check_', '/field_frame.hpp', '/twist_shaper/',
        ),
        'command/field_frame/field_frame.hpp': (
            '/twist_shaper/', '/families/', '/actuator/', '/chassis_loop/',
        ),
    }
    for path, forbidden in checks.items():
        # No upstream include path: these headers must compile from the repository alone.
        source = f'#include <{path}>\n'
        deps = subprocess.check_output(compiler + flags + ['-MM', '-'], input=source, text=True)
        paths = shlex.split(deps.replace('\\\n', ''))[1:]
        resolved = '\n'.join(str(Path(name).resolve()) for name in paths)
        matches = [name for name in forbidden if name in resolved]
        if matches:
            raise SystemExit(f'Unrelated implementation dependency in {path}: {matches}')
    print('Field-frame data and rotation dependencies isolated')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--ctlkit-source', type=Path,
                        help='Use an external ctlkit checkout instead of fetching')
    args = parser.parse_args()
    # Read transitive include paths from the real VelocityAxisController build, not a vendor path.
    with tempfile.TemporaryDirectory(prefix='lunokhod_headers_') as directory:
        command = ['cmake', '-S', str(ROOT), '-B', directory,
                   '-DCMAKE_EXPORT_COMPILE_COMMANDS=ON',
                   '-DLUNOKHOD_DEV_BUILD=OFF', '-DLUNOKHOD_BUILD_VELOCITY_AXIS=ON',
                   '-DLUNOKHOD_BUILD_TWIST_SHAPER=OFF',
                   '-DLUNOKHOD_BUILD_CHASSIS_LOOP=OFF']
        if args.ctlkit_source:
            command.append(f'-DFETCHCONTENT_SOURCE_DIR_CTLKIT={args.ctlkit_source.resolve()}')
        subprocess.run(command, check=True)
        entries = json.loads((Path(directory) / 'compile_commands.json').read_text())
        axis_controller = next(
            entry for entry in entries
            if Path(entry['file']).resolve()
            == ROOT / 'actuator/axis/velocity/velocity_axis_controller.cpp')
        tokens = axis_controller.get('arguments') or shlex.split(axis_controller['command'])
        include_flags = []
        index = 0
        while index < len(tokens):
            token = tokens[index]
            if token in ('-I', '-isystem', '-iquote'):
                include_flags.extend(tokens[index:index + 2])
                index += 2
            elif token.startswith(('-I', '-isystem', '-iquote')):
                include_flags.append(token)
                index += 1
            else:
                index += 1
        check_headers(include_flags)
        check_actuator_dependencies(include_flags)
        check_command_dependencies()


if __name__ == '__main__':
    main()
