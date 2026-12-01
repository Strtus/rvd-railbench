"""Drop a successful loopback HTTP reply after the node dispatches a multi-axis command."""

import json
import socket
import threading

import pytest

from conftest import sim_profile, wait_for
from rvd_railnode.client import NodeClient, NodeError
from rvd_railnode.node import Node, Settings
from rvd_railnode.server import Handler, NodeServer, UserStore
from rvd_railnode.sim import SimBackend


def run_lost_ack_trial(directory, *, lose_release=False, ack_fault="lost"):
    # Keep the independent server-side witness out of the client's outcome.
    dropped = threading.Event()
    release_attempted = threading.Event()

    class DropFirstReply(Handler):
        def do_POST(self):
            if self.path == "/v1/release" and not release_attempted.is_set():
                release_attempted.set()
                if lose_release:
                    self.close_connection = True
                    self.connection.shutdown(socket.SHUT_RDWR)
                    return
            super().do_POST()

        def _reply(self, status, value):
            if self.path == "/v1/setpoint" and status == 200 and not dropped.is_set():
                dropped.set()
                if ack_fault == "wrong_sequence":
                    return super()._reply(200, {**value, "accepted_seq": value["accepted_seq"] + 1})
                if ack_fault == "truncated":
                    self.send_response(200)
                    self.send_header("Content-Length", "200")
                    self.end_headers()
                    self.wfile.write(b"{")
                self.close_connection = True
                self.connection.shutdown(socket.SHUT_RDWR)
                return
            super()._reply(status, value)

    token = "loopback-trial-" * 3
    users = directory / "users.json"
    users.write_text(json.dumps({"operator": token}), encoding="utf-8")
    profile = sim_profile()
    profile["axes"]["z"].update(hold=True, park=0.3, park_speed=0.25)
    device = SimBackend(profile, allow_motion=True)
    node = Node(device, Settings(poll_s=0.02, lease_ttl_s=3.0))
    server = NodeServer(("127.0.0.1", 0), node, UserStore(users))
    server.RequestHandlerClass = DropFirstReply
    node.start()
    thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True)
    thread.start()

    try:
        wait_for(lambda: node.snapshot()["sensors"]["encoders"]["ok"])
        with NodeClient(f"http://127.0.0.1:{server.server_port}", token) as client:
            lease = client.acquire("stream", ["x", "z"], period_s=0.1, timeout_s=0.8, heartbeat_s=0.1)
            targets, speeds = {"x": 0.04, "z": 0.32}, {"x": 0.2, "z": 0.1}
            deadline = client.clock() + lease["timeout_s"]
            with pytest.raises(NodeError) as uncertain:
                client.setpoint(targets, speeds, deadline=deadline)
            assert uncertain.value.status is None and dropped.is_set() and release_attempted.is_set()
            assert client.lease is None
            with pytest.raises(NodeError, match="holds no control lease"):
                client.setpoint(targets, speeds)
            assert device.commands == 1
            stale_body = {"lease_id": lease["lease_id"], "instance_id": lease["instance_id"], "seq": 1,
                          "deadline": deadline, "position": targets, "speed": speeds}
            with pytest.raises(NodeError) as duplicate:
                client.request("POST", "/v1/setpoint", stale_body)
            assert duplicate.value.status == 409
            # The node cannot see a lost reply. It stops on scoped release, or on watchdog expiry.
            reason = "stream_timeout" if lose_release else "released"
            wait_for(lambda: node.snapshot()["reason"] == reason
                     and node.snapshot()["armed"] == ["z"])
            stopped = client.state(fresh=True)
            assert stopped["control"] is None and stopped["state"] == "holding"
            assert device.commands == 1
            replacement = client.acquire("stream", ["x", "z"], period_s=0.1, timeout_s=0.8)
            assert lease["lease_id"] != replacement["lease_id"]
            with pytest.raises(NodeError) as stale:
                client.request("POST", "/v1/setpoint", {**stale_body, "seq": 2,
                                                       "deadline": client.clock() + 0.8})
            assert stale.value.status == 409 and device.commands == 1
            receipt = client.setpoint({axis: stopped["position"][axis] for axis in targets}, speeds)
            assert receipt["accepted_seq"] == 1 and device.commands == 2
            return {"injection": f"node applied setpoint, HTTP response {ack_fault}",
                    "release_request_lost": lose_release,
                    "client_execution_outcome": "unknown", "client_confirmations_for_lost_command": 0,
                    "simulator_dispatches_for_lost_command": 1,
                    "duplicate_request_http_status": duplicate.value.status, "stop_reason": stopped["reason"],
                    "axes_held_after_stop": stopped["armed"], "old_lease_http_status": stale.value.status,
                    "new_lease_accepted_seq": receipt["accepted_seq"]}
    finally:
        server.shutdown()
        server.server_close()
        thread.join()
        node.close()


@pytest.mark.parametrize(("lose_release", "ack_fault"), [
    (False, "lost"), (True, "lost"), (False, "truncated"), (False, "wrong_sequence"),
])
def test_lost_stream_ack_does_not_replay_or_restore_revoked_control(tmp_path, lose_release, ack_fault):
    run_lost_ack_trial(tmp_path, lose_release=lose_release, ack_fault=ack_fault)
