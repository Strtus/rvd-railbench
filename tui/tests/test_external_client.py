import json
import socket
from concurrent.futures import ThreadPoolExecutor
from contextlib import contextmanager
from dataclasses import FrozenInstanceError

import pytest

from rvdlab.external_client import Observation, run_controller


@contextmanager
def gateway(tmp_path, exchange):
    with socket.create_server(("127.0.0.1", 0)) as listener, ThreadPoolExecutor(max_workers=1) as executor:
        listener.settimeout(5)
        ready = tmp_path / "ready.json"
        ready.write_text(json.dumps({"host": "127.0.0.1", "port": listener.getsockname()[1],
                                     "period_s": 0.5, "token": "local-test"}), encoding="utf-8")

        def serve():
            peer, _ = listener.accept()
            with peer, peer.makefile("rb") as incoming:
                peer.settimeout(5)
                assert incoming.readline() == b"HELLO local-test\n"
                exchange(peer, incoming)

        future = executor.submit(serve)
        try:
            yield ready
        finally:
            future.result(timeout=5)


def test_runs_until_end_with_measured_hill_positions(tmp_path):
    steps = 1025

    def exchange(peer, incoming):
        for k in range(steps):
            peer.sendall(f"STATE {k} {0.5*k} {100 + 2*k} 1 -2.5 0\n".encode())
            assert incoming.readline().split() == [b"REF", str(k).encode(), b"1", b"-2.5", b"0", b"0", b"-0.5", b"0"]
        peer.sendall(b"END COMPLETE MAX_STEPS\n")

    seen = []

    def controller(sample):
        seen.append(sample)
        return sample.position_m, (0, -0.5, 0)

    with gateway(tmp_path, exchange) as ready:
        assert run_controller(ready, controller) == ("COMPLETE", "MAX_STEPS")
    assert len(seen) == steps
    assert seen[-1] == Observation(steps - 1, (steps - 1) * 0.5, 100 + 2 * (steps - 1), (1, -2.5, 0), 0.5)
    with pytest.raises(FrozenInstanceError):
        seen[0].step = 1


def test_callback_can_stop_normally(tmp_path):
    def exchange(peer, incoming):
        peer.sendall(b"STATE 0 1 2 0 0 0\n")
        assert incoming.readline() == b"STOP 0\n"
        peer.sendall(b"END STOPPED CLIENT_STOP\n")

    with gateway(tmp_path, exchange) as ready:
        assert run_controller(ready, lambda _: None) == ("STOPPED", "CLIENT_STOP")


def test_runtime_can_end_before_first_observation(tmp_path):
    def exchange(peer, _):
        peer.sendall(b"END FAULT READ_FAILED\n")

    with gateway(tmp_path, exchange) as ready:
        assert run_controller(ready, lambda _: pytest.fail("unexpected callback")) == ("FAULT", "READ_FAILED")


@pytest.mark.parametrize("next_line", [
    b"STATE 2 1 4 0 0 0\n", b"STATE 1 0 4 0 0 0\n",
    b"STATE 1 1 3 0 0 0\n", b"STATE 1 1 4 0 inf 0\n", b"END COMPLETE\n",
])
def test_rejects_invalid_followup(tmp_path, next_line):
    def exchange(peer, incoming):
        peer.sendall(b"STATE 0 0 3 0 0 0\n")
        assert incoming.readline().startswith(b"REF 0 ")
        peer.sendall(next_line)

    with gateway(tmp_path, exchange) as ready, pytest.raises(ValueError):
        run_controller(ready, lambda obs: (obs.position_m, (0, 0, 0)))


def test_missing_end_and_callback_errors_propagate(tmp_path):
    with gateway(tmp_path, lambda *_: None) as ready, pytest.raises(ConnectionError, match="before END"):
        run_controller(ready, lambda _: None)

    def send_state(peer, incoming):
        peer.sendall(b"STATE 0 3 2 0 0 0\n")
        assert not incoming.readline()

    def unavailable(_):
        raise RuntimeError("controller unavailable")

    with gateway(tmp_path, send_state) as ready, pytest.raises(RuntimeError, match="controller unavailable"):
        run_controller(ready, unavailable)
    with gateway(tmp_path, send_state) as ready, pytest.raises(ValueError, match="finite 3-vectors"):
        run_controller(ready, lambda obs: (obs.position_m, (0, float("nan"), 0)))


@pytest.mark.parametrize("bad_field", [{"host": "192.0.2.1"}, {"period_s": 0}, {"token": "private\ndata"}])
def test_invalid_ready_file_is_rejected_before_connecting(tmp_path, monkeypatch, bad_field):
    monkeypatch.setattr(socket, "create_connection", lambda *_args, **_kwargs: pytest.fail("unexpected connection"))
    ready = tmp_path / "ready.json"
    ready.write_text(json.dumps({"host": "127.0.0.1", "port": 5000, "period_s": 1, "token": "private",
                                 **bad_field}), encoding="utf-8")
    with pytest.raises(ValueError) as error:
        run_controller(ready, lambda _: None)
    assert "private" not in str(error.value)
