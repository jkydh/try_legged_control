#!/usr/bin/env python3
"""Run low-speed bound using the shared standing, ramp and stop sequence."""
import os
import sys

# Catkin's devel relay sets __file__ to this source file; installed scripts
# reside beside trot_forward.py as well.
sys.path.insert(0, os.path.dirname(os.path.realpath(__file__)))
from trot_forward import main


if __name__ == '__main__':
    raise SystemExit(main(gait='bound'))
