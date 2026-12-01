from unittest.mock import Mock

import pytest

from rvd_railnode.node import Node
from rvd_railnode.profile import SIMULATOR
from rvd_railnode.sim import SimBackend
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
    finally:
        bridge.close()
