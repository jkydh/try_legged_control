#!/usr/bin/env python3
"""Prepare Colt MPC model libraries without opening motor or IMU devices."""
import pathlib
import re
import subprocess
import tempfile


ROOT = pathlib.Path(__file__).resolve().parents[2]
CONFIG = ROOT / "src/legged_control/legged_controllers/config/colt"
URDF = ROOT / "src/colt/urdf/colt.urdf"


def replace_setting(text, name, value):
    result, count = re.subn(r"^(\s*" + name + r"\s+)\S+", r"\g<1>" + value, text, flags=re.MULTILINE)
    if count != 1:
        raise ValueError("Expected exactly one " + name + " setting")
    return result


def main():
    directory = pathlib.Path(tempfile.mkdtemp(prefix="colt_mpc_models_"))
    task = directory / "task.info"
    content = (CONFIG / "task.info").read_text()
    content = replace_setting(content, "modelFolderCppAd", str(directory / "models"))
    content = replace_setting(content, "recompileLibrariesCppAd", "true")
    task.write_text(content)
    subprocess.run(["rosrun", "legged_controllers", "prepare_colt_models", str(task), str(URDF),
                    str(CONFIG / "reference.info")], check=True)
    task.write_text(replace_setting(content, "recompileLibrariesCppAd", "false"))
    # The subsequent ROS launch is commonly run with sudo.
    directory.chmod(0o755)
    print("Prepared task file:", task, flush=True)


if __name__ == "__main__":
    main()
