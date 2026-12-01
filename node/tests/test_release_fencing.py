from __future__ import annotations

import threading
from concurrent.futures import ThreadPoolExecutor

import pytest
from test_server import connect, served  # served provides the loopback HTTPS node

from rvd_railnode.client import NodeError


def test_late_release_keeps_same_operators_new_lease(make_node, monkeypatch):
    node = make_node(lease_ttl_s=10)
    args = {"mode": "stream", "axes": ["x"], "period_s": 0.1, "timeout_s": 0.5}
    old = node.acquire("alice", args)
    stop_completed, return_from_stop = threading.Event(), threading.Event()
    original_wait = node._await
    release_thread = None

    def delayed_wait(*args, **kwargs):
        result = original_wait(*args, **kwargs)
        if threading.current_thread() is release_thread:
            stop_completed.set()
            assert return_from_stop.wait(5), "timed out waiting for the replacement lease"
        return result

    def release_old():
        nonlocal release_thread
        release_thread = threading.current_thread()
        return node.release("alice", {"lease_id": old["lease_id"]})

    monkeypatch.setattr(node, "_await", delayed_wait)
    with ThreadPoolExecutor(max_workers=1) as workers:
        release = workers.submit(release_old)
        try:
            assert stop_completed.wait(5), "old release never reached its stop completion"
            node.stop("bob")
            replacement = node.acquire("alice", args)
            assert replacement["lease_id"] != old["lease_id"]
        finally:
            return_from_stop.set()
        assert release.result(timeout=5) == {"released": True}

    ack = node.setpoint("alice", {"lease_id": replacement["lease_id"], "seq": 1,
                                  "deadline": node.clock() + 0.4, "position": {"x": 0.1}, "speed": 1.0})
    assert ack["accepted_seq"] == 1


def test_client_retains_control_after_definite_setpoint_rejection(served):
    with connect(served) as client:
        lease = client.acquire("stream", ["x"], period_s=0.1, timeout_s=0.5)
        with pytest.raises(NodeError, match="deadline") as rejected:
            client.setpoint({"x": 0.1}, 1.0, deadline=client.clock() - 1)
        assert rejected.value.status == 409 and client.lease is lease
        assert client.setpoint({"x": 0.1}, 1.0)["accepted_seq"] == 2
        stopped = client.stop()
        assert stopped["reason"] == "operator_stop:alice" and stopped["control"] is None
