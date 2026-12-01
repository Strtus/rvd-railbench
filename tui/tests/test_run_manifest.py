import hashlib
import json
from pathlib import Path

import pytest

from rvdlab.__main__ import main
from rvdlab.run_manifest import seal_run, verify_run


def sha(path: Path) -> str:
    return hashlib.sha256(path.read_bytes()).hexdigest()


def recording(directory, *, writer="launcher", rail="bridge", controller="pfcr-dqp", **extra_metadata):
    metadata = {"schema_version": 1, "controller": controller, "rail": rail}
    metadata.update(extra_metadata)
    if writer is not None:
        metadata.update(run_manifest_required=True, run_manifest_writer=writer)
        (directory / "commands.jsonl").write_text("", encoding="utf-8")  # Valid early stop before first command.
    files = {"metadata.json": json.dumps(metadata), "configuration.ini": "[mapping]\n",
             "controller.csv": "k\n#complete,0\n", "events.jsonl": "", "summary.json": '{"controller_steps":0}'}
    for name, data in files.items():
        (directory / name).write_text(data, encoding="utf-8")
    (directory / "checksums.sha256").write_text(
        "".join(f"{sha(directory / name)}  {name}\n" for name in files), encoding="ascii")
    return directory


def test_bridge_seal_covers_core_node_sensors_and_bridge_commands(tmp_path, capsys):
    run = recording(tmp_path, controller="external-reference")
    old_checksums = (run / "checksums.sha256").read_bytes()
    for name in ("sensors.csv", "bridge_commands.csv"):
        (run / name).write_text("k\n", encoding="ascii")
    provenance = {"axes": {"x": {"backend": "simulated"}}}
    seal_run(run, source="node-bridge", provenance=provenance)
    seal_run(run, source="node-bridge", provenance=provenance)
    assert (run / "checksums.sha256").read_bytes() == old_checksums
    assert json.loads((run / "rail_node.json").read_text()) == provenance
    manifest = json.loads((run / "run_manifest.json").read_text())
    assert set(manifest["files"]) == {"checksums.sha256", "commands.jsonl", "rail_node.json",
                                      "sensors.csv", "bridge_commands.csv"}
    assert main(["verify", str(run)]) == 0
    assert "node-bridge" in capsys.readouterr().out


@pytest.mark.parametrize("name", ["metadata.json", "commands.jsonl", "rail_node.json", "sensors.csv",
                                  "bridge_commands.csv", "checksums.sha256"])
def test_changed_file_fails_without_resealing(tmp_path, name):
    run = recording(tmp_path)
    for sidecar in ("sensors.csv", "bridge_commands.csv"):
        (run / sidecar).write_text("x\n")
    seal_run(run, source="node-bridge", provenance={"id": "profile"})
    original = (run / "run_manifest.json").read_bytes()
    if name == "checksums.sha256":
        path = run / name
        path.write_text("\n".join(reversed(path.read_text().splitlines())) + "\n")
    else:
        with (run / name).open("ab") as stream:
            stream.write(b" extra")
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        verify_run(run)
    with pytest.raises(ValueError, match="SHA-256 mismatch"):
        seal_run(run, source="node-bridge", provenance={"id": "profile"})
    assert (run / "run_manifest.json").read_bytes() == original


def test_historical_record_is_limited_and_read_only(tmp_path, capsys):
    run = recording(tmp_path, writer=None)
    (run / "rail_node.json").write_text('{"old": true}')
    before = {path.name: path.read_bytes() for path in run.iterdir()}
    assert main(["verify", str(run)]) == 0
    assert "Legacy (limited)" in capsys.readouterr().out
    assert verify_run(run).source == "unknown"
    assert {path.name: path.read_bytes() for path in run.iterdir()} == before


@pytest.mark.parametrize("rail,controller", [("bridge", "pfcr-dqp"), ("simulator", "external-reference")])
def test_interrupted_new_run_fails_and_does_not_downgrade(tmp_path, capsys, rail, controller):
    run = recording(tmp_path, rail=rail, controller=controller)
    assert main(["verify", str(run)]) == 1
    assert "unsealed" in capsys.readouterr().err
    (run / "checksums.sha256").unlink()
    assert main(["verify", str(run)]) == 1
    assert "checksums.sha256" in capsys.readouterr().err


def test_no_sensor_sample_before_abort_is_verifiable(tmp_path):
    run = recording(tmp_path)
    with pytest.raises(ValueError, match="rail_node.json"):
        seal_run(run, source="node-bridge")
    seal_run(run, source="node-bridge", provenance={"axes": {}})
    assert verify_run(run).coverage == "sealed"
    (run / "commands.jsonl").unlink()
    with pytest.raises(ValueError, match="commands.jsonl"):
        verify_run(run)


def test_runtime_native_manifest_cross_language_format(tmp_path):
    run = recording(tmp_path, writer="runtime", rail="bridge")
    files = {name: sha(run / name) for name in ("checksums.sha256", "commands.jsonl")}
    (run / "run_manifest.json").write_text(json.dumps({"schema_version": 1, "source": "node-bridge", "files": files}))
    assert verify_run(run).coverage == "sealed"  # Direct bridge never claimed to know the node's profile.


def test_reject_late_extra_sensor_record_and_missing_listed_file(tmp_path):
    run = recording(tmp_path, rail="simulator")
    seal_run(run, source="local-simulator")
    (run / "sensors.csv").write_text("x\n")
    with pytest.raises(ValueError, match="sensors.csv"):
        verify_run(run)


@pytest.mark.parametrize("field,value", [("schema_version", True), ("schema_version", 2), ("source", "node-bridge"),
                                         ("files", {"../unrelated": "0" * 64}), ("files", [])])
def test_unrecognized_or_inconsistent_manifest_fails(tmp_path, field, value):
    run = recording(tmp_path, rail="simulator")
    seal_run(run, source="local-simulator")
    path = run / "run_manifest.json"
    record = json.loads(path.read_text())
    record[field] = value
    path.write_text(json.dumps(record))
    with pytest.raises(ValueError):
        verify_run(run)


def test_missing_or_unexpected_core_files_fail(tmp_path):
    run = recording(tmp_path, writer=None)
    checksums = run / "checksums.sha256"
    original = checksums.read_text()
    checksums.write_text(original + "0" * 64 + "  ../unrelated\n")
    with pytest.raises(ValueError, match="invalid entry"):
        verify_run(run)
    checksums.write_text("".join(line for line in original.splitlines(keepends=True) if "metadata.json" not in line))
    with pytest.raises(ValueError, match="missing metadata.json"):
        verify_run(run)


def test_verify_external_candidates_individually_and_together(tmp_path, capsys):
    run = tmp_path / "run"
    run.mkdir()
    artifact = tmp_path / "my controller.py"
    params = tmp_path / "params.json"
    artifact.write_bytes(b"test code")
    params.write_bytes(b"{}")
    identity = {"version": "v1.2", "artifact": {"sha256": sha(artifact), "bytes": 9},
                "parameters": {"sha256": sha(params), "bytes": 2}}
    recording(run, rail="simulator", controller="external-reference", external_controller=identity)
    seal_run(run, source="local-simulator")
    assert verify_run(run, parameters_file=params).coverage == "sealed"
    assert main(["verify", str(run), "--controller-file", str(artifact), "--parameters-file", str(params)]) == 0
    report = capsys.readouterr().out
    assert "Controller file matches" in report and "Parameters file matches" in report
    params.write_bytes(b"[]")
    assert main(["verify", str(run), "--parameters-file", str(params)]) == 1
    assert "parameters fingerprint mismatch" in capsys.readouterr().err
    artifact.unlink()
    assert main(["verify", str(run), "--controller-file", str(artifact)]) == 1


@pytest.mark.parametrize("writer", [None, "launcher"])
def test_candidate_requires_a_recorded_fingerprint(tmp_path, writer):
    run = recording(tmp_path, writer=writer, rail="simulator", controller="external-reference")
    if writer:
        seal_run(run, source="local-simulator")
    assert verify_run(run).coverage == ("sealed" if writer else "legacy-limited")
    with pytest.raises(ValueError, match="no recorded external controller artifact fingerprint"):
        verify_run(run, controller_file=run / "controller.csv")


@pytest.mark.parametrize("identity", [
    None, {}, {"version": ""}, {"version": "a\nb"}, {"path": "controller.py"},
    {"artifact": {"sha256": "A" * 64, "bytes": 0}},
    {"parameters": {"sha256": "0" * 64, "bytes": False}},
    {"parameters": {"sha256": "0" * 64, "bytes": -1}},
])
def test_malformed_recorded_external_identity_cannot_be_sealed(tmp_path, identity):
    run = recording(tmp_path, rail="simulator", controller="external-reference", external_controller=identity)
    with pytest.raises(ValueError, match="invalid external"):
        seal_run(run, source="local-simulator")
