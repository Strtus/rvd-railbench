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


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="rvdlab example", description="Export a runnable example to a new directory.")
    parser.add_argument("example", choices=["simulink"])
    parser.add_argument("directory", type=Path)
    args = parser.parse_args(argv)
    destination = args.directory.absolute()
    try:
        source = find_root() / "examples" / args.example
        if destination.exists() or destination.is_symlink():
            raise FileExistsError(f"destination already exists: {destination}")
        destination.parent.mkdir(parents=True, exist_ok=True)
        with tempfile.TemporaryDirectory(dir=destination.parent) as temp:
            staged = Path(temp) / args.example
            staged.mkdir()
            for name in SIMULINK_FILES:
                shutil.copyfile(source / name, staged / name)
            staged.rename(destination)
    except (OSError, ProjectError) as error:
        print(f"Could not export {args.example}: {error}", file=sys.stderr)
        return 1
    print(f"Exported Simulink example to {destination}")
    print("In MATLAB, open this directory and run run_rvdlab_simulink_demo.")
    print(f"Set RVDLAB_DEMO_PYTHON to {sys.executable} if MATLAB uses a different Python.")
    return 0
