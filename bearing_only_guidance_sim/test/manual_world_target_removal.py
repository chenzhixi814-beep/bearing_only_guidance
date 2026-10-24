#!/usr/bin/env python3
"""Run isolated selected-target deletion sessions; normal Ctrl+C is tested separately."""
import os
from pathlib import Path
import subprocess
import sys

if __name__ == '__main__':
    env = dict(os.environ, GUIDANCE_SITL_TEST='1')
    raise SystemExit(subprocess.call([sys.executable, '-m', 'pytest', '-q', '-s',
        str(Path(__file__).with_name('test_sitl_acceptance.py')), '-k', 'delete', *sys.argv[1:]], env=env))
