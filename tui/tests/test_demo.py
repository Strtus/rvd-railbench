import json
import shutil
from pathlib import Path

import pytest

from conftest import ROOT
from rvdlab import demo
from rvdlab.project import find_build


def test_demo_refuses_to_overwrite(tmp_path, capsys):
    existing = tmp_path / "experiment"
    existing.mkdir()
    (existing / "summary.json").write_text("original")
    assert demo.main([str(existing)]) == 2
    assert "already exists" in capsys.readouterr().err
    assert (existing / "summary.json").read_text() == "original"


def test_demo_explains_a_missing_runtime(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(demo, "find_root", lambda: tmp_path)
    assert demo.main([str(tmp_path / "experiment")]) == 2
    assert "rail_main and rail_replay" in capsys.readouterr().err
    assert not (tmp_path / "experiment").exists()


def test_demo_uses_packaged_simulator_and_verifies_the_record(tmp_path, monkeypatch, capsys):
    compiled = find_build(ROOT)
    if compiled.rail_main is None or compiled.rail_replay is None:
        pytest.skip("build the native simulator and replay to exercise the full demo")
    runtime = tmp_path / "installed" / "rvdlab" / "runtime"
    (runtime / "bin").mkdir(parents=True)
    for executable in (compiled.rail_main, compiled.rail_replay):
        shutil.copy2(executable, runtime / "bin")
    for folder in ("policies", "configs"):
        shutil.copytree(ROOT / folder, runtime / folder)
    (runtime / "runtime.json").write_text('{"project":"rvd_railbench"}')
    monkeypatch.setattr(demo, "find_root", lambda: runtime)
    other_build = tmp_path / "other build"
    other_build.mkdir()
    (other_build / compiled.rail_main.name).write_bytes(b"invalid binary")
    monkeypatch.setenv("RVD_BUILD_DIR", str(other_build))
    monkeypatch.setenv("RVDLAB_PROFILES", str(other_build))
    monkeypatch.setenv("RVDLAB_NODE", str(other_build))
    monkeypatch.chdir(tmp_path)

    assert demo.main(["my first run"]) == 0
    output = capsys.readouterr().out
    record = Path("my first run")
    assert str(record.resolve()) in output
    assert "DOCKED / CONTACT" in output
    assert "Record: sealed" in output
    assert "replayed" in output and "maximum output error 0" in output
    metadata = json.loads((record / "metadata.json").read_text())
    assert metadata["hardware"] is False and metadata["clock"] == "virtual-monotonic"
    assert (record / "checksums.sha256").is_file()
