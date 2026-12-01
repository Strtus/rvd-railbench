import json

import pytest

from rvdlab.axis_sources import AxisSourceError, AxisSources, load_axis_sources


def write_layout(path, **updates):
    axes = {"x": {"source": "physical"}, "y": {"source": "fixed", "position_m": 0.125},
            "z": {"source": "simulated", "initial_m": -0.25}}
    axes.update(updates)
    path.write_text(json.dumps({"axes": axes}), encoding="utf-8")
    return path


def test_declared_virtual_coordinates_ignore_node_positions(tmp_path):
    layout = AxisSources.from_file(write_layout(tmp_path / "rail.axes.json"))
    assert (layout.physical, layout.simulated, layout.fixed) == (("x",), ("z",), ("y",))
    assert layout.initial_positions({}) == {"y": 0.125, "z": -0.25}
    assert layout.initial_positions({"z": 99}) == {"y": 0.125, "z": -0.25}
    assert layout.describe() == {"x": {"source": "physical"},
                                 "y": {"source": "fixed", "position_m": 0.125, "tolerance_m": 1e-9},
                                 "z": {"source": "simulated", "initial_m": -0.25}}


def test_legacy_virtual_coordinate_requires_node_position():
    legacy = AxisSources.legacy(("z",))
    with pytest.raises(AxisSourceError, match="explicit initial_m"):
        legacy.initial_positions({"x": 0.1, "y": 0.0})
    assert legacy.initial_positions({"z": -0.03}) == {"z": -0.03}
    assert legacy.describe()["z"]["initial_from"] == "node_position"
    assert AxisSources.legacy().initial_positions({}) == {}


def test_fixed_coordinate_checks_target_and_velocity(tmp_path):
    layout = AxisSources.from_file(write_layout(tmp_path / "rig.json",
                                   y={"source": "fixed", "position_m": 0.125, "tolerance_m": 0.0005}))
    layout.validate_fixed({"y": 0.1254}, {"y": -1e-13})
    for target, speed in [(0.1256, 0), (0.125, 0.002), (0.125, -0.002)]:
        with pytest.raises(AxisSourceError, match="fixed y"):
            layout.validate_fixed({"y": target}, {"y": speed})
    with pytest.raises(AxisSourceError, match="finite"):
        layout.validate_fixed({"y": float("nan")}, {"y": 0})


def test_effective_speed_uses_only_physical_axis_capabilities(tmp_path):
    caps = {"x": {"min_speed": 0.005, "max_speed": 0.5}}
    rig = write_layout(tmp_path / "rig.json")
    for external in (False, True):
        assert AxisSources.from_file(rig).speed_floors(caps, external=external) == {"x": 0.005}
    for configured, effective in [(0.01, 0.01), (0.001, 0.005), (0, 0.005)]:
        write_layout(rig, x={"source": "physical", "min_speed_m_s": configured})
        layout = AxisSources.from_file(rig)
        assert layout.speed_floors(caps) == layout.speed_floors(caps, external=True) == {"x": effective}
    write_layout(rig, x={"source": "physical", "min_speed_m_s": 0.6})
    with pytest.raises(AxisSourceError, match="exceeds"):
        AxisSources.from_file(rig).speed_floors(caps)
    both_virtual = AxisSources.legacy(("y", "z"))
    assert both_virtual.speed_floors(caps) == {"x": 0.05}
    assert both_virtual.speed_floors(caps, external=True) == {"x": 0.005}


def test_config_files_and_active_profiles_discover_one_layout(tmp_path):
    rail = tmp_path / "my-rail.ini"
    controller = tmp_path / "controller.ini"
    assert load_axis_sources([controller, rail], simulated=("z",)).path is None
    sidecar = write_layout(rail.with_suffix(".axes.json"))
    assert load_axis_sources([rail, controller, rail]).path == sidecar
    assert load_axis_sources([rail], simulated=("z",)).path == sidecar
    with pytest.raises(AxisSourceError, match="conflict"):
        load_axis_sources([rail], simulated=("y",))
    other = write_layout(controller.with_suffix(".axes.json"))
    with pytest.raises(AxisSourceError, match="multiple axis-source files"):
        load_axis_sources([controller, rail])
    assert load_axis_sources([controller, rail], explicit=other).path == other
    with pytest.raises(AxisSourceError, match="missing.json"):
        load_axis_sources([controller, rail], explicit=tmp_path / "missing.json")


@pytest.mark.parametrize("axis, spec, message", [
    ("y", {"source": "fixed"}, "position_m"),
    ("z", {"source": "simulated"}, "initial_m"),
    ("x", {"source": "physical", "initial_m": 1}, "unknown"),
    ("x", {"source": "physical", "min_speed_m_s": True}, "finite"),
    ("x", {"source": "physical", "min_speed_m_s": -1}, "nonnegative"),
    ("y", {"source": "fixed", "position_m": 0, "tolerance_m": -1}, "nonnegative"),
    ("z", {"source": "simulated", "initial_m": float("inf")}, "finite"),
    ("x", {"source": "fixed", "position_m": 0}, "at least one physical"),
])
def test_incomplete_or_incompatible_axis_sources_fail(tmp_path, axis, spec, message):
    path = write_layout(tmp_path / "rig.json", **{axis: spec})
    with pytest.raises(AxisSourceError, match=message):
        AxisSources.from_file(path)


def test_layout_requires_unique_explicit_coordinates(tmp_path):
    rig = tmp_path / "rig.json"
    rig.write_text('{"axes": {"x":{"source":"physical"}}}')
    with pytest.raises(AxisSourceError, match="exactly x, y and z"):
        AxisSources.from_file(rig)
    rig.write_text('{"axes":{"x":{"source":"physical", "source":"fixed"}}}')
    with pytest.raises(AxisSourceError, match="duplicate"):
        AxisSources.from_file(rig)
