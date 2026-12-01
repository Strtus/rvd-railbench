"""Exercise the packaged entry-point contract without connecting to any device."""

import copy
import sys
from contextlib import closing
from dataclasses import replace
from types import SimpleNamespace

import pytest

from rvd_railnode import drivers
from rvd_railnode.backend import Sample, create
from rvd_railnode.drivers import DriverSpec, get_driver, is_driver_name
from rvd_railnode.node import Node, Rejected, Settings
from rvd_railnode.profile import SIMULATOR, ProfileError, axes, validate, validate_builtin_snapshot
from rvd_railnode.sim import SimBackend


class CounterStage(SimBackend):
    name = "counter-stage"


def validate_counts(profile):
    if profile.get("encoder_units") != "mm":
        raise ValueError("encoder_units must be mm")


def count_bounds(axis):
    return axis["min_mm"] / 1000, axis["max_mm"] / 1000, 0.001


COUNTER = DriverSpec("counter-stage", CounterStage, validate_counts, count_bounds)
PROFILE = {"driver": COUNTER.name, "encoder_units": "mm",
           "axes": {"x": {"min_mm": -300, "max_mm": 400, "max_speed": 0.2, "tolerance": 0.001}}}


@pytest.fixture
def install(tmp_path, monkeypatch):
    """Create local installed-distribution metadata as wheel installation would."""
    monkeypatch.syspath_prepend(str(tmp_path))
    drivers._resolve.cache_clear()
    count = 0

    def register(name=COUNTER.name, export=COUNTER, target=None):
        nonlocal count
        count += 1
        dist = f"registryfixture{count}"
        metadata = tmp_path / f"{dist}-1.0.dist-info"
        metadata.mkdir()
        (metadata / "METADATA").write_text(f"Metadata-Version: 2.1\nName: {dist}\nVersion: 1.0\n", encoding="utf-8")
        attribute = f"driver_export_{count}"
        monkeypatch.setattr(sys.modules[__name__], attribute, export, raising=False)
        target = target or f"{__name__}:{attribute}"
        (metadata / "entry_points.txt").write_text(f"[{drivers.ENTRY_POINT_GROUP}]\n{name} = {target}\n",
                                                   encoding="utf-8")

    yield register
    drivers._resolve.cache_clear()


def test_installed_driver_validates_and_converts_native_configuration_before_open(install):
    install()
    profile = validate(PROFILE)
    driver = get_driver(profile["driver"])
    assert driver.evidence == "unknown" and driver.command_model == "unspecified"
    assert axes(profile)["x"].describe() == {
        "unit": "m", "minimum": -0.3, "maximum": 0.4, "max_speed": 0.2, "min_speed": 0.001,
        "tolerance": 0.001, "resolution": 0.001, "motion": True, "hold": False, "park": None, "park_speed": None,
    }
    backend = driver.open(profile, False, clock=lambda: 123.0)
    assert not backend.allow_motion and backend.read().time == 123.0
    with pytest.raises(ProfileError, match="counter-stage.*encoder_units"):
        validate({**PROFILE, "encoder_units": "wrong"})


@pytest.mark.parametrize(("claim", "site", "evidence"), [
    ("unknown", None, "unknown"), ("simulated", None, "simulated"), ("physical", None, "unknown"),
    ("physical", "physical", "physical"), ("physical", "simulated", "simulated"),
])
def test_installed_driver_read_only_and_motion_sessions_follow_normal_node_api(install, claim, site, evidence):
    # All sessions use the in-memory CounterStage. Evidence below describes declarations, not hardware attestation.
    install(export=replace(COUNTER, evidence=claim))
    settings = {**PROFILE, "device_kind": site} if site else PROFILE
    profile = validate(settings)
    request = {"mode": "stream", "axes": ["x"], "period_s": 0.1, "timeout_s": 1.0}
    for allowed in (False, True):
        with closing(Node(create(profile, allowed), Settings(poll_s=0.01), profile=profile)) as node:
            node.start()
            assert node.snapshot(fresh=True)["sensors"]["encoders"]["ok"]
            capabilities = node.capabilities()
            assert capabilities["backend"] == "counter-stage" and capabilities["motion_enabled"] is allowed
            assert (capabilities["driver_claim"], capabilities["driver_evidence"]) == (claim, evidence)
            assert capabilities["node_profile"]["driver"] == "counter-stage"
            if not allowed:
                with pytest.raises(Rejected, match="read-only"):
                    node.acquire("operator", request)
                continue
            lease = node.acquire("operator", request)
            node.setpoint("operator", {"lease_id": lease["lease_id"], "seq": 1, "deadline": node.clock() + 0.5,
                                      "position": {"x": 0.01}, "speed": 0.1})
            assert node.snapshot()["target"]["x"] == 0.01
            node.stop("operator")
            stopped = node.snapshot(fresh=True)
            assert stopped["control"] is None and stopped["armed"] == []


@pytest.mark.parametrize(("claim", "site"), [("unknown", "physical"), ("simulated", "physical"),
                                             ("physical", "virtual"), ("physical", None), ("physical", True)])
def test_site_kind_must_be_valid_and_cannot_upgrade_driver_claim(install, claim, site):
    install(export=replace(COUNTER, evidence=claim))
    with pytest.raises(ProfileError, match="device_kind"):
        validate({**PROFILE, "device_kind": site})
    with pytest.raises(ProfileError, match="physical declaration"):
        validate({**SIMULATOR, "device_kind": "physical"})


@pytest.mark.parametrize(("fault", "error"), [("missing-stop", "Backend"), ("permission", "permission"),
                                             ("missing-adopt", "adopt")])
def test_create_closes_driver_that_cannot_honor_profile(install, fault, error):
    closed = []

    def open_invalid(profile, allow_motion, *, clock):
        backend = CounterStage(profile, allow_motion, clock)
        names = ["name", "axes", "allow_motion", "active", "connected", "armed", "status",
                 "read", "arm", "command", "stop"]
        session = SimpleNamespace(**{name: getattr(backend, name) for name in names},
                                  close=lambda: closed.append(True))
        if fault == "missing-stop":
            del session.stop
        elif fault == "permission":
            session.allow_motion = not allow_motion
        return session  # No adopt method.

    install(export=replace(COUNTER, open=open_invalid))
    profile = copy.deepcopy(PROFILE)
    if fault == "missing-adopt":
        profile["axes"]["x"].update(hold=True, park=0.0)
    with pytest.raises(ProfileError, match=error):
        create(profile, False)
    assert closed == [True]


@pytest.mark.parametrize("bad_frame", [
    pytest.param({"positions": {"x": 0.1}}, id="missing-y"),
    pytest.param({"positions": {"x": 0.1, "y": 0.2, "z": 0.3}}, id="extra-z"),
    pytest.param({"positions": {}}, id="empty"),
    pytest.param({"positions": {"x": 0.1, "y": float("nan")}}, id="nan-position"),
    pytest.param({"positions": {"x": 0.1, "y": float("inf")}}, id="infinite-position"),
    pytest.param({"offset": float("nan")}, id="bad-time"),
    pytest.param({"offset": -0.21}, id="earlier-than-last-frame"),
    pytest.param({"offset": -0.1}, id="cached-between-polls"),
    pytest.param({"offset": 0.02}, id="future-time"),
    pytest.param({"duration": -0.001}, id="negative-duration"),
    pytest.param({"duration": float("inf")}, id="bad-duration"),
    pytest.param({"offset": 0.009, "duration": 0.004}, id="overruns-read-window"),
])
def test_node_rejects_entire_bad_feedback_frame_then_recovers(install, bad_frame):
    install()
    profile = copy.deepcopy(PROFILE)
    profile["axes"]["y"] = profile["axes"]["x"].copy()
    now = [100.0]
    clock = lambda: now[0]
    with closing(create(profile, False, clock)) as backend:
        node = Node(backend, clock=clock, profile=profile)
        backend.read = lambda: Sample({"x": 0.01, "y": 0.02}, clock(), 0.0)
        node._poll()
        original = node.snapshot()
        first = original["sensors"]["encoders"]
        assert first["ok"] and first["seq"] == 1
        now[0] += 0.2

        def bad_read():
            begin = clock()
            now[0] += 0.01
            return Sample(bad_frame.get("positions", {"x": 0.1, "y": 0.2}),
                          begin + bad_frame.get("offset", 0.0), bad_frame.get("duration", 0.002))

        backend.read = bad_read
        node._poll()
        rejected = node.snapshot()
        enc = rejected["sensors"]["encoders"]
        assert not enc["ok"] and enc["error"]
        assert rejected["position"] == original["position"] == {"x": 0.01, "y": 0.02}
        for field in ("seq", "sample_time", "read_s", "values"):
            assert enc[field] == first[field]

        backend.read = lambda: Sample({"x": 0.12, "y": 0.22}, clock(), 0.0)
        node._poll()
        recovered = node.snapshot()["sensors"]["encoders"]
        assert recovered["ok"] and recovered["error"] is None
        assert recovered["seq"] == 2 and recovered["values"] == {"x": 0.12, "y": 0.22}
        assert recovered["sample_time"] == clock()


def test_single_axis_feedback_on_a_coarse_clock_remains_valid(install):
    install()
    clock = lambda: 10.0
    with closing(create(PROFILE, False, clock)) as backend:
        node = Node(backend, clock=clock, profile=PROFILE)
        for sequence in (1, 2):
            node._poll()
            enc = node.snapshot()["sensors"]["encoders"]
            assert enc["ok"] and enc["seq"] == sequence
            assert enc["values"] == {"x": 0} and enc["sample_time"] == 10.0


def test_incomplete_feedback_during_shutdown_cannot_release_a_held_axis(install):
    install()
    profile = copy.deepcopy(PROFILE)
    profile["axes"]["y"] = profile["axes"]["x"].copy()
    profile["axes"]["x"].update(hold=True, park=0)
    clock = lambda: 20.0
    with closing(create(profile, True, clock)) as backend:
        node = Node(backend, clock=clock, profile=profile)
        backend.arm(["x"])
        backend.read = lambda: Sample({"y": 0.0}, clock(), 0.0)
        node._shutdown()
        assert backend.armed == {"x"} and backend.commands == 0


@pytest.mark.parametrize(("field", "value", "reason"), [
    ("name", "another-stage", "same name"),
    ("open", lambda profile: None, "incompatible open signature"),
    ("validate", None, "validate must be callable"),
    ("evidence", "unverified-mode", "evidence must be"),
    ("command_model", "raw-torque", "unsupported command model"),
])
def test_invalid_driver_registration_fails_before_device_access(install, field, value, reason):
    install(export=replace(COUNTER, **{field: value}))
    with pytest.raises(ProfileError, match=reason):
        validate(PROFILE)


@pytest.mark.parametrize("bounds", [(-1.0, 1.0, 0.0), (2.0, 1.0, 0.01), (0.0, float("inf"), 0.001)])
def test_driver_bounds_must_have_finite_ordered_limits_and_positive_resolution(install, bounds):
    install(export=replace(COUNTER, bounds=lambda axis: bounds))
    with pytest.raises(ProfileError, match="x\\.(resolution|maximum)|x: minimum"):
        validate(PROFILE)


def test_duplicate_packages_and_builtin_shadowing_are_rejected(install):
    install()
    install()
    install(name="simulator")
    for name in (COUNTER.name, "simulator"):
        with pytest.raises(ProfileError, match=f"conflicting registrations.*{name}"):
            get_driver(name)
    assert validate_builtin_snapshot(SIMULATOR) == SIMULATOR
    with pytest.raises(ProfileError, match="only simulator and modbus"):
        validate_builtin_snapshot(PROFILE)


def test_unknown_and_broken_plugins_do_not_fall_back_to_simulation(install):
    install(target="missing_rvdlab_driver_test_module:spec")
    with pytest.raises(ProfileError, match="cannot load installed driver 'counter-stage'"):
        get_driver(COUNTER.name)
    with pytest.raises(ProfileError, match="unknown driver 'not-installed'"):
        get_driver("not-installed")
    assert get_driver("simulator").open is SimBackend  # An unrelated broken driver does not block this rig.


def test_profile_cannot_name_code_to_import(monkeypatch):
    monkeypatch.setattr(drivers.metadata, "entry_points", lambda **_: pytest.fail("unexpected discovery"))
    assert is_driver_name("local-stage_v2")
    for name in ("other_module:factory", "C:/stage/plugin.py", "package.driver", "", None, [], {}):
        assert not is_driver_name(name)
        with pytest.raises(ProfileError, match="registered identifier"):
            validate({**PROFILE, "driver": name})


@pytest.mark.parametrize(("name", "evidence", "model"), [
    ("modbus", "physical", "independent-position"),
    ("simulator", "simulated", "independent-position"),
    ("coordinated-simulator", "simulated", "coordinated-position"),
    ("corexy-simulator", "simulated", "coordinated-position"),
])
def test_builtin_driver_metadata_matches_the_command_model(name, evidence, model):
    driver = get_driver(name)
    assert (driver.name, driver.evidence, driver.command_model) == (name, evidence, model)


def test_coordinated_simulator_rejects_unsupported_hold_at_validation():
    profile = copy.deepcopy(SIMULATOR)
    profile["driver"] = "coordinated-simulator"
    profile["axes"]["z"].update(hold=True, park=0)
    with pytest.raises(ProfileError, match="does not support holding"):
        validate(profile)
