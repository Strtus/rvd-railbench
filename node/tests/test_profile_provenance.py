import copy
import hashlib
import json

import pytest

from rvd_railnode.node import Node
from rvd_railnode.plc import PlcBackend
from rvd_railnode.profile import Axis
from rvd_railnode.provenance import profile_digest, profile_snapshot, verified_snapshot
from test_plc import PROFILE


def test_capabilities_freeze_only_calibration_and_motion_configuration():
    profile = copy.deepcopy(PROFILE)
    profile["modbus"].update(host="private.invalid", password="private-password")
    profile["axes"]["z"].update(note="private-note", start_m="private-extra")
    profile["mocap"] = {
        "host": "private-host", "local_ip": "private-ip",
        "trackers": {"private-tracker": {"sensor": 1, "to_rail": {
            "matrix": [[1, 0, 0], [0, 1, 0], [0, 0, 1]], "offset": [0.3, 0, 0], "note": "private-transform",
        }}},
    }
    # Constructing a PLC backend does not connect it; capability reads only use cached configuration.
    node = Node(PlcBackend(profile))
    caps = node.capabilities()
    snap, digest = caps["node_profile"], caps["node_profile_sha256"]
    assert "private" not in json.dumps(snap)
    assert snap["axes"]["z"]["scale"] == PROFILE["axes"]["z"]["scale"]
    tracker_id = hashlib.sha256(b"private-tracker").hexdigest()
    assert snap["mocap"]["trackers"][tracker_id]["to_rail"]["offset"] == [0.3, 0, 0]
    assert verified_snapshot(snap, digest, "modbus")
    snap["axes"]["z"]["zero"] += 1
    assert not verified_snapshot(snap, digest, "modbus")
    assert node.capabilities()["node_profile_sha256"] == digest
    assert verified_snapshot(node.capabilities()["node_profile"], digest, "modbus")


def test_unknown_fields_are_not_archived_even_with_matching_hash():
    node = Node(PlcBackend(PROFILE))
    snap = node.capabilities()["node_profile"]
    snap["modbus"]["host"] = "private.invalid"
    assert not verified_snapshot(snap, profile_digest(snap), "modbus")


def test_external_public_profile_is_independent_of_plugin_code_and_private_options(monkeypatch):
    profile = {"driver": "laboratory-stage", "axes": {"x": {"private": "do-not-record"}}, "poll_s": 0.1,
               "device_url": "do-not-record", "credentials": {"password": "do-not-record"}}
    axes = {"x": Axis("x", -1, 1, 0.1, 0.01, 0.001, True)}
    snapshot = profile_snapshot(profile, public_axes=axes)
    assert set(snapshot) == {"schema_version", "driver", "axes", "poll_s"}
    assert snapshot["axes"]["x"] == axes["x"].describe()
    assert "do-not-record" not in json.dumps(snapshot)
    monkeypatch.setattr("rvd_railnode.provenance.validate_builtin_snapshot", lambda *a: pytest.fail("loaded site profile"))
    monkeypatch.setattr("rvd_railnode.drivers.get_driver", lambda *a: pytest.fail("resolved a driver entry point"))
    assert verified_snapshot(snapshot, profile_digest(snapshot), "laboratory-stage")
    for key, bad in (("unit", "secret"), ("minimum", True), ("resolution", -0.001), ("host", "secret")):
        tampered = copy.deepcopy(snapshot)
        tampered["axes"]["x"][key] = bad
        assert not verified_snapshot(tampered, profile_digest(tampered), "laboratory-stage")


def test_corexy_public_profile_includes_only_typed_motor_and_simulator_settings():
    axes = {a: Axis(a, -1, 1, 0.1, 0.01, 0.001, True) for a in ("x", "y")}
    motors = {m: {"minimum": -1, "maximum": 1, "max_speed": 0.2, "acceleration": 0.3, "serial": "private"}
              for m in ("a", "b")}
    profile = {"driver": "corexy-simulator", "motors": motors,
               "axes": {"x": {"start": 0.5, "acceleration": 0.3}, "y": {}}}
    snapshot = profile_snapshot(profile, public_axes=axes)
    assert snapshot["simulation"]["x"] == {"start": 0.5, "acceleration": 0.3}
    assert set(snapshot["motors"]["b"]) == {"minimum", "maximum", "max_speed", "acceleration"}
    assert verified_snapshot(snapshot, profile_digest(snapshot), "corexy-simulator")
    for key, bad in (("maximum", 0.1), ("maximum", -1.0), ("max_speed", True), ("acceleration", 0),
                     ("serial", "private")):
        tampered = copy.deepcopy(snapshot)
        tampered["motors"]["b"][key] = bad
        assert not verified_snapshot(tampered, profile_digest(tampered), "corexy-simulator")


def test_v1_builtin_archive_does_not_discover_installed_drivers(monkeypatch):
    snapshot = profile_snapshot(PROFILE)
    assert "device_kind" not in snapshot
    monkeypatch.setattr("rvd_railnode.drivers.metadata.entry_points", lambda **k: pytest.fail("discovered site plugins"))
    assert verified_snapshot(snapshot, profile_digest(snapshot), "modbus")
    simulated_plc = profile_snapshot({**PROFILE, "device_kind": "simulated"})
    assert simulated_plc == {**snapshot, "device_kind": "simulated"}
    assert verified_snapshot(simulated_plc, profile_digest(simulated_plc), "modbus")
    simulated_plc["device_kind"] = "arbitrary"
    assert not verified_snapshot(simulated_plc, profile_digest(simulated_plc), "modbus")
