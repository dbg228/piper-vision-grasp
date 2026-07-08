#!/usr/bin/env python3
# -*- coding: utf-8 -*-

import os
import sys


def resolve_python_executable():
    explicit_python = os.environ.get('PIPER_PINOCCHIO_PYTHON')
    if explicit_python:
        return explicit_python

    prefer_system_python = os.environ.get('PIPER_PINOCCHIO_PREFER_SYSTEM_PYTHON', '1')
    if str(prefer_system_python).strip().lower() not in ('0', 'false', 'no', 'off'):
        system_python = '/usr/bin/python3'
        if os.path.exists(system_python):
            return system_python

    allow_conda = os.environ.get('PIPER_PINOCCHIO_ALLOW_CONDA', '0')
    if str(allow_conda).strip().lower() in ('1', 'true', 'yes', 'on'):
        conda_prefix = os.environ.get('CONDA_PREFIX')
        if conda_prefix:
            conda_python = os.path.join(conda_prefix, 'bin', 'python')
            if os.path.exists(conda_python):
                return conda_python

    return sys.executable


def main():
    current_dir = os.path.dirname(os.path.abspath(__file__))
    nested_script = os.path.join(current_dir, 'piper_pinocchio', 'piper_pinocchio.py')
    python_executable = resolve_python_executable()
    sys.stderr.write(
        "[piper_pinocchio_node] launching with python: %s\n" % python_executable
    )
    sys.stderr.flush()
    os.execv(python_executable, [python_executable, nested_script] + sys.argv[1:])


if __name__ == '__main__':
    main()
