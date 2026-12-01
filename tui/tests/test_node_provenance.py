import json
from pathlib import Path
from unittest.mock import Mock

import pytest

from rvd_railnode.backend import create
from rvd_railnode.node import Node
from rvd_railnode.profile import SIMULATOR, load
from rvd_railnode.provenance import profile_digest, profile_snapshot
from rvd_railnode.sim import SimBackend
from rvdlab.experiments import read_experiment
from rvdlab.remote import Bridge


def test_acquired_node_and_initial_feedback_are_frozen():
    caps = Node(SimBackend(SIMULATOR)).capabilities()
    client = Mock(lease=None)
    client.capabilities.return_value = caps
    client.state.return_value = {
        "position": {"x": 0.1, "y": 0.2, "z": 0.3}, "control": {"mode": "stream"}, "fault": None,
        "server_time": 1.5, "sensors": {"encoders": {"ok": True, "sample_time": 1.5, "seq": 1}},
    }
    bridge = Bridge(client, simulated=("z",))
    try:
        bridge.acquire()
        caps["node_profile"]["axes"]["x"]["maximum"] = -1
        assert bridge.answer(["READ"]).startswith("POS ")
        client.state.return_value["position"]["x"] += 0.4
        assert bridge.answer(["READ"]).startswith("POS ")
        note = bridge.describe()
        assert note["node_profile_status"] == "verified"
        assert note["node_profile"]["axes"]["x"]["maximum"] == 20
        assert note["initial_position_m"] == {"x": 0.1, "y": 0.2, "z": 0.3}
        assert note["axis_provenance"]["x"] == {
            "execution": "simulated", "backend": "node-simulator", "feedback": "node-simulator",
        }
        assert note["axis_provenance"]["z"]["feedback"] == "bridge-simulator"
    finally:
        bridge.close()


@pytest.mark.parametrize(("backend", "fields", "status", "execution"), [
    (None, {}, "unavailable", "unknown"),
    ("modbus", {}, "unavailable", "physical"),
    ("modbus", {"node_profile": {"password": "private"}}, "invalid", "unknown"),
])
def test_legacy_or_invalid_node_evidence(backend, fields, status, execution):
    caps = Node(SimBackend(SIMULATOR)).capabilities()
    caps.pop("node_profile")
    caps.pop("node_profile_sha256")
    caps.pop("driver_id", None)
    caps.pop("driver_claim", None)
    caps.pop("driver_evidence", None)
    caps.pop("command_model", None)
    client = Mock(lease=None)
    client.capabilities.return_value = {**caps, "backend": backend, **fields}
    bridge = Bridge(client)
    try:
        bridge.acquire()
        note = bridge.describe()
        assert note["node_profile"] is None
        assert note["node_profile_status"] == status
        assert note["axis_provenance"]["x"]["execution"] == execution
        assert note["initial_position_m"] is None
        assert note["command_model"] == "unspecified"
    finally:
        bridge.close()


@pytest.mark.parametrize(("backend", "claim", "reported", "kind", "expected"), [
    ("laboratory-axis", "unknown", "unknown", None, "unknown"),
    ("laboratory-axis", "physical", "physical", None, "unknown"),
    ("laboratory-axis", "physical", "physical", "physical", "physical"),
    ("laboratory-axis", None, "physical", "physical", "unknown"),
    ("laboratory-axis", "simulated", "physical", "physical", "unknown"),
    ("laboratory-axis", "physical", "unknown", "physical", "unknown"),
    ("laboratory-axis", "physical", "physical", "simulated", "unknown"),
    ("laboratory-axis", "physical", "simulated", "simulated", "simulated"),
    ("laboratory-axis", "simulated", "simulated", None, "simulated"),
    ("coordinated-simulator", "simulated", "simulated", None, "simulated"),
])
def test_driver_evidence_during_acquisition_and_archived_review(tmp_path, monkeypatch, backend, claim, reported,
                                                              kind, expected):
    simulator = SimBackend(SIMULATOR)
    caps = Node(simulator).capabilities()
    profile = {**SIMULATOR, "driver": backend}
    if kind is not None:
        profile["device_kind"] = kind
    snapshot = profile_snapshot(profile, public_axes=simulator.axes)
    caps.update(backend=backend, driver_id=backend, driver_claim=claim, driver_evidence=reported,
                command_model="coordinated-position",
                node_profile=snapshot, node_profile_sha256=profile_digest(snapshot))
    monkeypatch.setattr("rvd_railnode.drivers.get_driver", lambda *a: pytest.fail("loaded a site driver"))
    client = Mock(lease=None)
    client.capabilities.return_value = caps
    bridge = Bridge(client)
    try:
        bridge.acquire()
        note = bridge.describe()
        assert note["driver_id"] == note["node_backend"] == backend
        assert note["driver_claim"] == claim
        assert note["command_model"] == "coordinated-position"
        assert note["node_profile_status"] == "verified" and note["axis_evidence"]["x"] == expected
        assert bridge.node_encoder_evidence == expected
        assert note["axis_provenance"]["x"]["backend"] == backend
    finally:
        bridge.close()
    (tmp_path / "metadata.json").write_text(json.dumps({"rail": "bridge"}))
    (tmp_path / "rail_node.json").write_text(json.dumps(note))
    source = read_experiment(tmp_path).node_source
    assert source == ("bridge (axes unknown)" if expected == "unknown" else f"{expected} axes")
    if expected == "physical":
        note["node_profile_sha256"] = "0" * 64
    else:
        note["axis_provenance"]["x"]["execution"] = "physical"
    (tmp_path / "rail_node.json").write_text(json.dumps(note))
    assert read_experiment(tmp_path).node_source == "bridge (axes unknown)"


def test_modbus_site_declares_a_simulated_plc(tmp_path):
    axis = {"type": "pulse", "scale": 0.001, "max_speed": 1, "tolerance": 0.01, "start_m": 0, "stop_m": 1,
            "target_d": 2, "speed_d": 4, "encoder_d": 6, "zero": 0, "min_count": -100, "max_count": 100}
    snapshot = profile_snapshot({"driver": "modbus", "device_kind": "simulated",
                                 "modbus": {"host": "redacted", "m_base": 0, "d_base": 0},
                                 "axes": {a: axis for a in "xyz"}})
    caps = Node(SimBackend(SIMULATOR)).capabilities()
    caps.update(backend="modbus", driver_id="modbus", driver_claim="physical", driver_evidence="simulated",
                node_profile=snapshot, node_profile_sha256=profile_digest(snapshot))
    client = Mock(lease=None)
    client.capabilities.return_value = caps
    bridge = Bridge(client)
    try:
        bridge.acquire()
        note = bridge.describe()
        assert note["node_profile_status"] == "verified"
        assert note["axis_evidence"] == dict.fromkeys("xyz", "simulated")
        assert bridge.node_encoder_evidence == "simulated"
    finally:
        bridge.close()
    (tmp_path / "metadata.json").write_text(json.dumps({"rail": "bridge"}))
    (tmp_path / "rail_node.json").write_text(json.dumps(note))
    assert read_experiment(tmp_path).node_source == "simulated axes"


def test_conflicting_driver_id_prevents_physical_classification():
    caps = Node(SimBackend(SIMULATOR)).capabilities()
    client = Mock(lease=None)
    client.capabilities.return_value = {**caps, "driver_id": "laboratory-axis", "backend": "modbus"}
    bridge = Bridge(client)
    try:
        bridge.acquire()
        note = bridge.describe()
        assert note["node_profile_status"] == "invalid" and note["node_profile"] is None
        assert note["axis_evidence"] == dict.fromkeys("xyz", "unknown")
    finally:
        bridge.close()


@pytest.mark.parametrize("model", ["coordinated", "corexy"])
def test_packaged_xy_simulators_supply_simulated_encoder_evidence(model):
    profile = load(Path(__file__).resolve().parents[2] / "examples" / "portability" / f"xy-{model}-node.json")
    caps = Node(create(profile, allow_motion=True)).capabilities()
    client = Mock(lease=None)
    client.capabilities.return_value = caps
    bridge = Bridge(client, simulated=("z",), initial_positions={"z": 0.0})
    try:
        bridge.acquire()
        assert bridge.node_profile_status == "verified"
        assert bridge.node_encoder_evidence == "simulated"
    finally:
        bridge.close()
