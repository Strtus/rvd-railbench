import copy
import hashlib
import json

from rvd_railnode.node import Node
from rvd_railnode.plc import PlcBackend
from rvd_railnode.provenance import profile_digest, verified_snapshot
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
