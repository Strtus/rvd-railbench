import configparser
import csv
import json
from contextlib import closing
from types import SimpleNamespace

import pytest

from rvdlab import remote
from rvdlab.axis_sources import AxisSources
from rvdlab.config import RailConfig
from rvdlab.external import ExternalBridge
from rvdlab.remote import REMOTE_TIMING, Bridge, RemoteError, remote_override


class CaptureNode:
    """Only the configured axes exist. No socket or physical equipment backs this client."""

    def __init__(self, *axes, backend="simulator"):
        self.caps = {"backend": backend, "motion_enabled": True, "period_s": [0.1, 1.0],
                     "max_timeout_s": 2.0, "setpoint_watchdog_deadline": True, "axes": {}}
        self.position = {axis: 0.1 for axis in axes}
        self.target = {}
        for axis in axes:
            self.caps["axes"][axis] = {"unit": "m", "motion": True, "minimum": -1.0, "maximum": 1.0,
                                       "max_speed": 0.5, "min_speed": 0.001, "tolerance": 0.0005,
                                       "resolution": 0.0001}
        self.now = 100.0
        self.seq = 0
        self.lease = None
        self.leases = []
        self.commands = []
        self.reject_ack = False

    def capabilities(self):
        return self.caps

    def clock(self):
        return self.now

    def acquire(self, mode, axes, period_s, timeout_s):
        self.lease = {"mode": mode, "axes": tuple(axes), "period_s": period_s, "timeout_s": timeout_s}
        self.leases.append(self.lease)
        return self.lease

    def state(self, fresh=False):
        self.seq += 1
        return {"server_time": self.now, "position": self.position.copy(), "target": self.target.copy(),
                "sensors": {"encoders": {"ok": True, "error": None, "seq": self.seq,
                                         "sample_time": self.now, "values": self.position.copy()}},
                "control": self.lease, "fault": None, "reason": ""}

    def setpoint(self, target, speeds, **timing):
        self.commands.append((target.copy(), speeds.copy(), timing))
        if self.reject_ack:
            raise RuntimeError("acknowledgment lost")
        self.target.update(target)
        return {"accepted": True}

    def stop(self):
        self.lease = None

    def release(self):
        self.lease = None


def sources(tmp_path, physical=("x",), *, floor=0.02):
    axes = {a: {"source": "physical", "min_speed_m_s": floor} for a in physical}
    if "y" not in axes:
        axes["y"] = {"source": "fixed", "position_m": 0.0}
    axes["z"] = {"source": "simulated", "initial_m": -0.2}
    path = tmp_path / "rail.axes.json"
    path.write_text(json.dumps({"axes": axes}), encoding="utf-8")
    return AxisSources.from_file(path)


def read_position(bridge):
    words = bridge.answer(["READ"]).split()
    assert words[0] == "POS", words
    return [float(value) for value in words[1:4]]


def send(bridge, step, values):
    read_position(bridge)
    if isinstance(bridge, ExternalBridge):
        return bridge.answer(f"SEND_UNTIL {step} {values} 0.25".split())
    return bridge.answer(f"SEND {step} {values}".split())


def csv_rows(path):
    with path.open(encoding="utf-8", newline="") as stream:
        return list(csv.DictReader(stream))


@pytest.mark.parametrize("physical", [("x",), ("x", "y")], ids=["single-axis", "planar"])
def test_sparse_nodes_retain_measured_and_virtual_sources(tmp_path, monkeypatch, physical):
    node = CaptureNode(*physical)
    monkeypatch.setattr(remote, "time", SimpleNamespace(monotonic=node.clock))
    with closing(Bridge(node, sources=sources(tmp_path, physical))) as bridge:
        bridge.acquire(period_s=0.5)
        assert node.lease["axes"] == physical and node.lease["period_s"] == 0.5
        bridge.record(tmp_path / "sensors.csv")
        measured_y = 0.1 if "y" in physical else 0.0
        assert read_position(bridge) == pytest.approx([0.1, measured_y, -0.2])
        for step in range(2):
            assert send(bridge, step, f"0.099 {measured_y} 0.2 -0.03 0 0.2") == "ACK 0"
            target, speeds, _ = node.commands[-1]
            assert set(target) == set(speeds) == set(physical)
            assert speeds["x"] == pytest.approx(0.03)
            node.now += 0.25
        assert read_position(bridge)[2] == pytest.approx(-0.1)
        description = bridge.describe()
        assert description["simulated_start"] == {"z": -0.2}
        assert description["node_backend"] == "simulator"
        assert description["axis_sources"]["x"]["source"] == "physical"
        assert description["axis_sources"]["z"]["source"] == "simulated"
        assert description["axis_evidence"] == {
            "x": "simulated", "y": "simulated" if "y" in physical else "fixed", "z": "simulated",
        }
    sensors = csv_rows(tmp_path / "sensors.csv")
    assert all(float(row["enc_x"]) == 0.1 and row["enc_z"] == "" for row in sensors)
    for row in sensors:
        if "y" in physical:
            assert float(row["enc_y"]) == pytest.approx(0.1)
        else:
            assert row["enc_y"] == ""
    commands = csv_rows(tmp_path / "bridge_commands.csv")
    assert len(commands) == len(node.commands) == 2
    for row in commands:
        assert float(row["requested_velocity_x"]) == pytest.approx(-0.03)
        assert float(row["sent_speed_x"]) == pytest.approx(0.03)
        assert row["sent_speed_z"] == "" and row["acknowledged"] == "1"


@pytest.mark.parametrize("bridge_class", [Bridge, ExternalBridge])
@pytest.mark.parametrize(("fixed_target", "fixed_speed"), [(0.001, 0.0), (0.0, 0.01)])
def test_fixed_axis_rejection_precedes_dispatch_and_releases_lease(tmp_path, bridge_class,
                                                                  fixed_target, fixed_speed):
    node = CaptureNode("x")
    with closing(bridge_class(node, sources=sources(tmp_path))) as bridge:
        bridge.acquire()
        bridge.record(tmp_path / "sensors.csv")
        read_position(bridge)
        values = f"0 0.101 {fixed_target} -0.2 0.03 {fixed_speed} 0"
        request = f"SEND {values}" if bridge_class is Bridge else f"SEND_UNTIL {values} 0.25"
        reply = bridge.answer(request.split())
        assert reply.startswith("ERR") and "fixed y" in reply
        assert not node.commands and node.lease is None
    row, = csv_rows(tmp_path / "bridge_commands.csv")
    assert row["acknowledged"] == "0" and row["status"] == "rejected"
    assert row["sent_speed_x"] == ""


@pytest.mark.parametrize("confirmed", [True, False])
def test_legacy_speed_floor_records_the_actual_send_and_acknowledgment(tmp_path, confirmed):
    node = CaptureNode("x", "y", "z")
    node.reject_ack = not confirmed
    with closing(Bridge(node)) as bridge:
        bridge.acquire()
        bridge.record(tmp_path / "sensors.csv")
        reply = send(bridge, 0, "0.101 0.1 0.1 0.001 0 0")
        if confirmed:
            assert reply == "ACK 0"
        else:
            assert reply.startswith("ERR")
        assert node.commands[0][1]["x"] == pytest.approx(0.05)
    row, = csv_rows(tmp_path / "bridge_commands.csv")
    assert row["acknowledged"] == str(int(confirmed))
    assert row["status"] == ("acknowledged" if confirmed else "unconfirmed")
    assert float(row["requested_velocity_x"]) == 0.001
    assert float(row["sent_speed_x"]) == pytest.approx(0.05)


@pytest.mark.parametrize(("backend", "evidence"), [("custom-future-backend", "unknown"), ("modbus", "physical")])
def test_execution_evidence_is_scoped_to_the_reported_backend(tmp_path, backend, evidence):
    node = CaptureNode("x", backend=backend)
    with closing(Bridge(node, sources=sources(tmp_path))) as bridge:
        bridge.acquire()
        description = bridge.describe()
        assert description["axis_evidence"]["x"] == evidence
        assert description["evidence_basis"] == "reported_node_backend"


@pytest.mark.parametrize("bridge_class", [Bridge, ExternalBridge])
def test_requested_speed_above_node_limit_does_not_reach_client(tmp_path, bridge_class):
    node = CaptureNode("x")
    with closing(bridge_class(node, sources=sources(tmp_path))) as bridge:
        bridge.acquire()
        bridge.record(tmp_path / "sensors.csv")
        read_position(bridge)
        values = "0 0.101 0 -0.2 0.51 0 0"
        request = f"SEND {values}" if bridge_class is Bridge else f"SEND_UNTIL {values} 0.25"
        assert bridge.answer(request.split()).startswith("ERR")
        assert not node.commands and node.lease is None
    row, = csv_rows(tmp_path / "bridge_commands.csv")
    assert row["status"] == "rejected" and row["sent_speed_x"] == ""


@pytest.mark.parametrize("bridge_class", [Bridge, ExternalBridge])
def test_explicit_speed_floor_rejects_small_nonzero_reference(tmp_path, bridge_class):
    node = CaptureNode("x")
    with closing(bridge_class(node, sources=sources(tmp_path))) as bridge:
        bridge.acquire(period_s=0.5)
        bridge.record(tmp_path / "sensors.csv")
        assert send(bridge, 0, "0.101 0 -0.2 0.03 0 0") == "ACK 0"
        target, speeds, timing = node.commands[0]
        assert target == {"x": 0.101} and speeds == {"x": 0.03}
        if bridge_class is ExternalBridge:
            assert timing["deadline"] == node.now + 0.25
        reply = send(bridge, 1, "0.101 0 -0.2 0.003 0 0")
        assert reply.startswith("ERR") and len(node.commands) == 1
    rows = csv_rows(tmp_path / "bridge_commands.csv")
    assert [r["acknowledged"] for r in rows] == ["1", "0"]
    assert rows[1]["sent_speed_x"] == ""


@pytest.mark.parametrize("bridge_class", [Bridge, ExternalBridge])
def test_quantized_zero_speed_hold_requires_completed_target(tmp_path, bridge_class):
    node = CaptureNode("x")
    with closing(bridge_class(node, sources=sources(tmp_path))) as bridge:
        bridge.acquire()
        assert send(bridge, 0, "0.10001 0 -0.2 0 0 0") == "ACK 0"
        assert node.commands[-1][1] == {"x": node.caps["axes"]["x"]["min_speed"]}
        assert send(bridge, 1, "0.12 0 -0.2 0.03 0 0") == "ACK 0"
        # The client still reports 0.1: a new target at 0.1 cannot acknowledge the pending move.
        assert send(bridge, 2, "0.1 0 -0.2 0 0 0").startswith("ERR")
        assert len(node.commands) == 2 and node.lease is None


@pytest.mark.parametrize("legacy", [False, True], ids=["explicit", "legacy-floor"])
@pytest.mark.parametrize("reverse", [False, True], ids=["first-step", "reversal"])
def test_final_signed_dispatch_respects_configured_acceleration(tmp_path, legacy, reverse):
    axes = ("x", "y", "z") if legacy else ("x",)
    node = CaptureNode(*axes)
    layout = None if legacy else sources(tmp_path)
    acceleration_limit = 0.06 if reverse else 0.04
    rail_config = RailConfig(acceleration_m_s2=(acceleration_limit, 0.2, 0.2))
    request_speed = 0.001 if legacy else 0.05
    y_and_z = "0.1 0.1" if legacy else "0 -0.2"
    with closing(Bridge(node, sources=layout, rail_config=rail_config)) as bridge:
        bridge.acquire(period_s=1.0)
        bridge.record(tmp_path / "sensors.csv")
        forward = send(bridge, 0, f"0.11 {y_and_z} {request_speed} 0 0")
        if reverse:
            assert forward == "ACK 0"
            assert node.commands[0][1]["x"] == pytest.approx(0.05)
            node.now += 1.0
            response = send(bridge, 1, f"0.09 {y_and_z} {-request_speed} 0 0")
        else:
            response = forward
        assert response.startswith("ERR") and "acceleration" in response.lower()
        assert len(node.commands) == int(reverse) and node.lease is None
    row = csv_rows(tmp_path / "bridge_commands.csv")[-1]
    assert row["status"] == "rejected" and row["sent_speed_x"] == ""


@pytest.mark.parametrize("bad_setting", ["period", "speed-floor"])
def test_incompatible_node_capabilities_are_rejected_before_acquiring(tmp_path, bad_setting):
    node = CaptureNode("x")
    floor = 0.6 if bad_setting == "speed-floor" else 0.02
    if bad_setting == "period":
        node.caps["period_s"] = [0.75, 1.0]
    with closing(Bridge(node, sources=sources(tmp_path, floor=floor))) as bridge:
        with pytest.raises((ValueError, RuntimeError), match="period|speed"):
            bridge.acquire(period_s=0.5)
        assert not node.leases and not node.commands


def test_declared_clock_uncertainty_budget_is_checked_before_acquire(tmp_path):
    node = CaptureNode("x")
    with closing(Bridge(node, sources=sources(tmp_path), timing={"clock_skew_s": 0.001})) as bridge:
        with pytest.raises(RemoteError, match="clock uncertainty"):
            bridge.acquire(period_s=0.5)
        assert not node.leases


def test_node_cannot_supply_fresh_polls_at_requested_half_second_period(tmp_path):
    node = CaptureNode("x")
    node.caps["poll_s"] = 0.6
    with closing(ExternalBridge(node, sources=sources(tmp_path))) as bridge:
        with pytest.raises(RemoteError, match="polling"):
            bridge.acquire(period_s=0.5)
        assert not node.leases


@pytest.mark.parametrize("legacy", [False, True], ids=["declared", "legacy-timing"])
def test_launch_override_retains_the_preflight_timing_budget(tmp_path, legacy):
    custom = {"clock_skew_s": 0.075, "communication_timeout_s": 0.42, "measurement_late_s": 0.12}
    layout = None if legacy else sources(tmp_path)
    node = CaptureNode("x", "y", "z")
    with closing(Bridge(node, sources=layout, timing=custom)) as bridge:
        bridge.acquire(period_s=0.5)
        expected = REMOTE_TIMING if legacy else custom
        assert bridge.timing == expected
        override = configparser.ConfigParser()
        override.read_string(remote_override(17, bridge.timing))
        assert {key: float(value) for key, value in override["rail"].items()} == expected
        assert override["simulation"].getint("max_steps") == 17
