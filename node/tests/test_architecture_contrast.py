"""The same Cartesian request through two simulated rail-node HTTP services."""

import json
import threading
from contextlib import contextmanager

import pytest
from conftest import wait_for

from rvd_railnode.backend import create
from rvd_railnode.client import NodeClient, NodeError
from rvd_railnode.node import Node, Settings
from rvd_railnode.server import NodeServer, UserStore


@contextmanager
def serve_stage(driver, users_file):
    limits = {"minimum": -0.5, "maximum": 0.5, "max_speed": 0.5, "acceleration": 5.0, "tolerance": 0.0001}
    profile = {"driver": driver, "poll_s": 0.02, "axes": {"x": dict(limits), "y": dict(limits)}}
    if driver == "corexy-simulator":
        profile["motors"] = {m: {"minimum": -0.2, "maximum": 0.2, "max_speed": 0.5, "acceleration": 5.0}
                             for m in ("a", "b")}
    node = Node(create(profile, allow_motion=True), Settings.from_profile(profile))
    with NodeServer(("127.0.0.1", 0), node, UserStore(users_file)) as server:
        node.start()
        thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True)
        thread.start()
        try:
            with NodeClient(f"http://127.0.0.1:{server.server_port}", "s" * 40) as client:
                assert client.state(fresh=True)["sensors"]["encoders"]["ok"]
                yield client
        finally:
            server.shutdown()
            thread.join()
            node.close()


@pytest.mark.parametrize(("y", "out_of_range_motor"), [(0.09, "A"), (-0.09, "B")])
def test_cartesian_target_passes_coordinated_but_exceeds_one_corexy_belt(tmp_path, y, out_of_range_motor):
    # Both Cartesian axes admit the request. Depending on the sign of Y, A=X+Y or B=X-Y would be 0.21 m.
    target, speed = {"x": 0.12, "y": y}, {"x": 0.4, "y": 0.4}
    users = tmp_path / "users.json"
    users.write_text(json.dumps({"operator": "s" * 40}), encoding="utf-8")
    for driver in ("coordinated-simulator", "corexy-simulator"):
        with serve_stage(driver, users) as client:
            assert client.state()["position"] == {"x": 0.0, "y": 0.0}
            assert client.capabilities()["driver_evidence"] == "simulated"
            client.acquire("stream", ["x"], period_s=0.2, timeout_s=2.0)
            with pytest.raises(NodeError, match="not part of this lease"):
                client.setpoint(target, speed)
            assert client.state(fresh=True)["position"] == {"x": 0.0, "y": 0.0}
            client.release()
            client.acquire("stream", ["x", "y"], period_s=0.2, timeout_s=2.0)
            if driver == "coordinated-simulator":
                assert client.setpoint(target, speed)["accepted_seq"] == 1

                def both_at_goal():
                    pos = client.state(fresh=True)["sensors"]["encoders"]["values"]
                    # X/Y share one scalar progress even though their two target distances differ.
                    assert pos["x"] / target["x"] == pytest.approx(pos["y"] / target["y"], abs=1e-10)
                    return pos == pytest.approx(target, abs=1e-8)

                wait_for(both_at_goal, timeout=2.0)
            else:
                with pytest.raises(NodeError, match=f"motor {out_of_range_motor} target"):
                    client.setpoint(target, speed)
                wait_for(lambda: client.state()["armed"] == [])
                for _ in range(2):
                    state = client.state(fresh=True)
                    assert state["control"] is None
                    assert state["sensors"]["encoders"]["values"] == {"x": 0.0, "y": 0.0}
                    assert state["device"]["motor_positions_m"] == {"a": 0.0, "b": 0.0}
