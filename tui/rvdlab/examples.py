"""Export editable copies of the examples that match this runtime."""

from __future__ import annotations

import argparse
import shutil
import sys
import tempfile
from pathlib import Path

from .project import ProjectError, find_root

SIMULINK_FILES = (
    "rvdlab_external_demo.slx",
    "run_rvdlab_simulink_demo.m",
    "RvdLabExternalIO.m",
    "RvdLabHillDynamics.m",
    "rail-demo.ini",
)
PYTHON_FILES = (
    "run_approach.py", "controller.py", "parameters.json", "score_approach.py", "README.md",
    "x.ini", "x.axes.json", "x-node.json", "xy.ini", "xy.axes.json", "xy-node.json",
    "xy-coordinated-node.json", "xy-corexy-node.json",
)
EXAMPLES = {"simulink": ("simulink", SIMULINK_FILES), "python": ("portability", PYTHON_FILES)}


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="rvdlab example", description="Export a runnable example to a new directory.")
    parser.add_argument("example", choices=EXAMPLES)
    parser.add_argument("directory", type=Path)
    args = parser.parse_args(argv)
    destination = args.directory.absolute()
    try:
        layout, files = EXAMPLES[args.example]
        source = find_root() / "examples" / layout
        if destination.exists() or destination.is_symlink():
            raise FileExistsError(f"destination already exists: {destination}")
        destination.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=destination.parent) as temp:
            staged = Path(temp) / args.example
            staged.mkdir()
            for name in files:
                asset = source / name
                if not asset.is_file():
                    raise ProjectError(f"missing {asset}. Install the matching RVDLAB release or use its source checkout.")
                shutil.copyfile(asset, staged / name)
            staged.rename(destination)
    except (OSError, ProjectError) as error:
        print(f"Could not export {args.example}: {error}", file=sys.stderr)
        return 1
    if args.example == "simulink":
        print(f"Exported Simulink example to {destination}")
        print("In MATLAB, open this directory and run run_rvdlab_simulink_demo.")
        print(f"Set RVDLAB_DEMO_PYTHON to {sys.executable} if MATLAB uses a different Python.")
    else:
        print(f"Exported Python example to {destination}")
        print("Open this directory and run: python run_approach.py --layout xy")
        print(f"Use the Python environment that exported it: {sys.executable}")
    return 0
