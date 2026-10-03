#!/usr/bin/env python3
"""List and compile each supported model's isolated header dependency closure."""

import argparse
import os
from pathlib import Path
import shlex
import shutil
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
MODELS = {
    'diff': ('fixed_wheel', '{1.0f, 0.25f}'),
    'mecanum': ('fixed_wheel', '{0.5f, 0.5f, 0.25f}'),
    'omni': ('fixed_wheel', '{0.5f, 0.0f, 0.25f}'),
    'ackermann': ('axle_steered', '{{2.0f, 1.0f, 1.0f, 0.25f}}'),
}


def check(model, level, list_files):
    family, geometry = MODELS[model]
    root = f'families/{family}/models/{model}'
    scope = f'lunokhod::{family}::{model}'
    if level == 'math':
        header = f'{root}/kinematics/kinematics.hpp'
        kind = 'Kinematics<3>' if model == 'omni' else 'Kinematics'
        source = f'''#include <{header}>
int main() {{
    const {scope}::{kind} model{geometry};
    const auto result = model.inverse_kinematics({{}});
    (void)result;
}}
'''
    else:
        header = f'{root}/solver/kinematics_solver.hpp'
        config = ('{{2.0f, 1.0f, 1.0f, 0.25f}, {0.0f, 0.0f, 0.0f, 0.0f}}'
                  if model == 'ackermann' else '{' + geometry + '}')
        source = f'''#include <interfaces/kinematics_solver_interface.hpp>
#include <{header}>
int main() {{
    using Solver = {scope}::KinematicsSolver;
    lunokhod::ControllerCore<Solver> core{{Solver{config}}};
    const auto result = core.step({{}}, {{}}, 0.01f);
    (void)result;
}}
'''
    compiler = shlex.split(os.environ.get('CXX', 'c++'))
    flags = ['-std=c++17', '-Wall', '-Wextra', '-Werror', '-fno-exceptions', '-fno-rtti']
    deps = subprocess.check_output(
        compiler + flags + ['-I', str(ROOT), '-x', 'c++', '-MM', '-'],
        input=source, text=True)
    tokens = shlex.split(deps.replace('\\\n', ' '))
    files = sorted({Path(token).resolve().relative_to(ROOT)
                    for token in tokens[1:] if token != '-'})
    env = dict(os.environ)
    for key in ('CPATH', 'CPLUS_INCLUDE_PATH', 'C_INCLUDE_PATH'):
        env.pop(key, None)
    with tempfile.TemporaryDirectory(prefix='lunokhod_minimal_') as directory:
        isolated = Path(directory)
        for relative in files:
            target = isolated / relative
            target.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(ROOT / relative, target)
        subprocess.run(
            compiler + flags + ['-I', directory, '-x', 'c++', '-fsyntax-only', '-'],
            input=source, text=True, cwd=directory, env=env, check=True)
    print(f'{model}/{level}: {len(files)} headers compiled without the repository include path')
    if list_files:
        for relative in files:
            print(relative.as_posix())


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--model', choices=MODELS)
    parser.add_argument('--level', choices=('math', 'checked'))
    parser.add_argument('--list-files', action='store_true')
    args = parser.parse_args()
    for model in ([args.model] if args.model else MODELS):
        for level in ([args.level] if args.level else ('math', 'checked')):
            if model == 'omni' and level == 'checked':
                if args.model and args.level:
                    parser.error('Omni has no checked solver; only --level math is supported')
                continue
            check(model, level, args.list_files)


if __name__ == '__main__':
    main()
