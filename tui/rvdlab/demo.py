"""Run the packaged ideal-rail rendezvous and verify the recorded controller outputs."""

from __future__ import annotations

import argparse
import subprocess
import sys
from pathlib import Path

from .config import DEFAULT_FILES, MODEL_ID
from .experiments import read_experiment
from .run_manifest import verify_run
from .project import ProjectError, find_build, find_root


def main(argv: list[str] | None = None) -> int:
    parser = argparse.ArgumentParser(prog="rvdlab demo", description=__doc__)
    parser.add_argument("directory", type=Path, help="new directory for the simulated experiment")
    args = parser.parse_args(argv)
    directory = args.directory.resolve()
    try:
        if directory.exists():
            raise ProjectError(f"experiment directory already exists: {directory}")
        root = find_root()
        build = find_build(root, use_env=False)
        if build.rail_main is None or build.rail_replay is None:
            raise ProjectError("the demo requires rail_main and rail_replay in this installation or build")

        model = root / "policies" / MODEL_ID
        command = [str(build.rail_main)]
        for name in DEFAULT_FILES:
            command.extend(["--config", name])
        command.extend(["--fast", "--noise", "0", "--max-steps", "500", "--model-dir", str(model),
                        "--experiment-dir", str(directory), "--log", str(directory / "trajectory.csv")])
        run = subprocess.run(command, cwd=root, capture_output=True, text=True, errors="replace")
        if run.returncode:
            print(run.stderr.strip() or run.stdout.strip(), file=sys.stderr)
            return run.returncode
        record = read_experiment(directory)
        if not record or not record.complete or (record.outcome, record.reason) != ("DOCKED", "CONTACT"):
            raise ProjectError(f"the simulation did not complete its rendezvous; inspect {directory}")
        print(f"Simulation: {record.outcome} / {record.reason} ({record.steps} controller steps)")
        print(f"Experiment: {directory}")

        integrity = verify_run(directory)
        print(f"Record: {integrity.coverage} ({integrity.file_count} files checked)")
        replay = subprocess.run([build.rail_replay, directory, model], cwd=root, capture_output=True,
                                text=True, errors="replace")
        if replay.returncode:
            print(replay.stderr.strip() or replay.stdout.strip(), file=sys.stderr)
            return replay.returncode
        print(f"Verified: {replay.stdout.strip()}")
        return 0
    except (ProjectError, OSError, ValueError) as error:
        print(f"rvdlab demo: {error}", file=sys.stderr)
        return 2
