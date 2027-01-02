#!/usr/bin/env python3
"""Prepare final_rc MPC libraries without opening motor or IMU ports."""
import argparse
import pathlib
import re
import subprocess
import tempfile


ROOT = pathlib.Path(__file__).resolve().parents[2]
CONFIG = ROOT / 'src/final_rc/config'
URDF = ROOT / 'src/final_rc/urdf/final_rc.urdf'


def replace_setting(text, name, value):
    text, count = re.subn(r'^(\s*' + name + r'\s+)\S+', lambda m: m.group(1) + value,
                          text, flags=re.MULTILINE)
    if count != 1:
        raise ValueError('Expected exactly one ' + name + ' setting')
    return text


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--hardware', action='store_true', help='use the simulation-aligned hardware task and reference')
    args = parser.parse_args()
    config = ROOT / 'src/colt_motor_hw/config' if args.hardware else CONFIG
    task_name = 'final_rc_sim_aligned_task.info' if args.hardware else 'task.info'
    reference_name = 'final_rc_sim_aligned_reference.info' if args.hardware else 'reference.info'
    directory = pathlib.Path(tempfile.mkdtemp(prefix='final_rc_mpc_models_'))
    directory.chmod(0o755)
    task = directory / 'task.info'
    content = (config / task_name).read_text()
    content = replace_setting(content, 'modelFolderCppAd', str(directory / 'models'))
    content = replace_setting(content, 'recompileLibrariesCppAd', 'true')
    task.write_text(content)
    subprocess.run(['rosrun', 'legged_controllers', 'prepare_colt_models', str(task), str(URDF),
                    str(config / reference_name)], check=True)
    task.write_text(replace_setting(content, 'recompileLibrariesCppAd', 'false'))
    print('Prepared task file:', task, flush=True)


if __name__ == '__main__':
    main()
