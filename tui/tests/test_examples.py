import shutil

import pytest

from rvdlab import examples
from rvdlab.__main__ import main

from conftest import ROOT


@pytest.mark.parametrize(("name", "layout", "files", "config_name"), [
    ("simulink", "simulink", examples.SIMULINK_FILES, "rail-demo.ini"),
    ("python", "portability", examples.PYTHON_FILES, "parameters.json"),
])
def test_export_copies_example_without_overwriting_edits(tmp_path, monkeypatch, name, layout, files, config_name):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(examples, "find_root", lambda: ROOT)
    assert main(["example", name, "my models/approach"]) == 0
    destination = tmp_path / "my models/approach"
    assert {file.name for file in destination.iterdir()} == set(files)
    for filename in files:
        assert (destination / filename).read_bytes() == (ROOT / "examples" / layout / filename).read_bytes()
    config = destination / config_name
    config.write_text("user configuration")
    assert main(["example", name, str(destination)]) == 1
    assert config.read_text() == "user configuration"


@pytest.mark.parametrize(("name", "layout", "file"), [
    ("simulink", "simulink", "rvdlab_external_demo.slx"),
    ("python", "portability", "run_approach.py"),
])
def test_export_incomplete_installation_leaves_no_partial_example(tmp_path, monkeypatch, name, layout, file):
    root = tmp_path / "installed"
    source = root / "examples" / layout
    source.mkdir(parents=True)
    shutil.copy(ROOT / "examples" / layout / file, source)
    monkeypatch.setattr(examples, "find_root", lambda: root)
    destination = tmp_path / "export"
    assert main(["example", name, str(destination)]) == 1
    assert not destination.exists()
