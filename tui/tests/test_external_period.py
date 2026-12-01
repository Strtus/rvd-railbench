"""External timing depends on the selected plant and source of feedback."""

import pytest

from conftest import ROOT
from rvdlab import external, project
from rvdlab.config import ConfigError, load_profile


def test_external_period_validates_only_the_selected_plant(tmp_path):
    config = tmp_path / "period.ini"
    config.write_text("[controller]\nperiod_s = 0.02\n", encoding="utf-8")
    assert load_profile(ROOT, [config], external=True).rail.period_s == 0.02
    with pytest.raises(ConfigError, match="PFCR artifact"):
        load_profile(ROOT, [config])

    config.write_text("[simulation]\nmode = plc\n[controller]\nperiod_s = 0.02\n", encoding="utf-8")
    with pytest.raises(ConfigError, match="PLC delay"):
        load_profile(ROOT, [config], external=True)
    assert load_profile(ROOT, [config], external=True, bridged=True).rail.period_s == 0.02

    config.write_text("[controller]\nperiod_s = 3\n", encoding="utf-8")
    assert load_profile(ROOT, [config], external=True).rail.period_s == 3


@pytest.mark.parametrize("explicit", [True, False], ids=["explicit", "companion"])
def test_external_simulator_rejects_axis_sources_before_publishing(tmp_path, monkeypatch, capsys, explicit):
    monkeypatch.setattr(project, "find_build", lambda root: project.Build(rail_main=tmp_path / "unused"))
    monkeypatch.setattr(external, "_run", lambda *args: pytest.fail("unexpected application start"))
    ready = tmp_path / "ready.json"
    single_axis = ROOT / "examples" / "portability" / "x.ini"
    config = ROOT / "examples" / "simulink" / "rail-demo.ini" if explicit else single_axis
    args = ["--root", str(ROOT), "--config", str(config), "--ready-file", str(ready), "--max-steps", "1"]
    if explicit:
        args.extend(["--axis-sources", str(single_axis.with_suffix(".axes.json"))])
    assert external.main(args) == 2
    assert "axis sources require --node" in capsys.readouterr().err
    assert not ready.exists()


def test_external_cli_uses_selected_plant_for_period_preflight(tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(project, "find_build", lambda root: project.Build(rail_main=tmp_path / "unused"))
    monkeypatch.setattr(external, "_run", lambda *args: 0)  # Preflight only, without opening a connection.
    override = tmp_path / "period.ini"
    override.write_text("[controller]\nperiod_s = 0.02\n[simulation]\nplc_delay_s = 0.03\n", encoding="utf-8")
    node = tmp_path / "node.json"
    node.write_text("{}", encoding="utf-8")
    args = ["--root", str(ROOT), "--config", str(ROOT / "examples" / "simulink" / "rail-demo.ini"),
            "--config", str(override), "--max-steps", "1", "--ready-file", str(tmp_path / "ready.json")]
    assert external.main(args) == 2
    assert "PLC delay" in capsys.readouterr().err
    assert external.main([*args, "--node", str(node)]) == 0
