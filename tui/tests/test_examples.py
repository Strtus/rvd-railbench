import shutil

from rvdlab import examples
from rvdlab.__main__ import main

from conftest import ROOT


def test_export_copies_model_code_and_config_without_overwriting_edits(tmp_path, monkeypatch):
    monkeypatch.chdir(tmp_path)
    monkeypatch.setattr(examples, "find_root", lambda: ROOT)
    assert main(["example", "simulink", "my models/approach"]) == 0
    destination = tmp_path / "my models/approach"
    assert {file.name for file in destination.iterdir()} == set(examples.SIMULINK_FILES)
    for name in examples.SIMULINK_FILES:
        assert (destination / name).read_bytes() == (ROOT / "examples/simulink" / name).read_bytes()
    config = destination / "rail-demo.ini"
    config.write_text("user configuration")
    assert main(["example", "simulink", str(destination)]) == 1
    assert config.read_text() == "user configuration"


def test_export_incomplete_installation_leaves_no_partial_example(tmp_path, monkeypatch):
    root = tmp_path / "installed"
    source = root / "examples/simulink"
    source.mkdir(parents=True)
    name = examples.SIMULINK_FILES[0]
    shutil.copy(ROOT / "examples/simulink" / name, source)
    monkeypatch.setattr(examples, "find_root", lambda: root)
    destination = tmp_path / "export"
    assert main(["example", "simulink", str(destination)]) == 1
    assert not destination.exists()
