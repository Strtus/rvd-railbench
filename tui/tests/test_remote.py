import copy
import csv
import io
import json
import subprocess
import threading
import time
from pathlib import Path

import pytest
from rich.console import Console
from textual.widgets import Button, Input, Select, Static

from conftest import ROOT

pytest.importorskip("rvd_railnode")
from rvd_railnode.node import Node, Settings  # noqa: E402
from rvd_railnode.profile import SIMULATOR, validate  # noqa: E402
from rvd_railnode.server import NodeServer, UserStore  # noqa: E402
from rvd_railnode.sim import SimBackend  # noqa: E402

from rvdlab.app import RvdLabApp  # noqa: E402
from rvdlab.config import MODEL_ID  # noqa: E402
from rvdlab.project import find_build  # noqa: E402
from rvdlab.run_manifest import verify_run  # noqa: E402
from rvdlab.remote import (  # noqa: E402
    REMOTE_TIMING, SPEED_FLOOR, Bridge, SensorLog, SimAxis, connect, connection_path, move, remote_override,
)

START = (18.0, 0.03, -0.02)


class FakeMocap:
    host, port = "127.0.0.1", 3883
    trackers = {"Chaser": {"to_rail": {}}, "Target": {}}

    def start(self) -> None:
        pass

    def close(self) -> None:
        pass

    def state(self) -> dict:
        chaser = {"valid": True, "reason": None, "age_s": 0.01, "received": 5.0, "source_time": 100.0, "frames": 3,
                  "position_raw": [1.0, 2.0, 3.0], "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0],
                  "rail": {"x": 18.0, "y": 0.03, "z": -0.02}}
        return {"trackers": {"Chaser": chaser, "Target": {"valid": False, "reason": "no pose received"}}}


class MovingMocap(FakeMocap):
    def __init__(self):
        self.frame = 0

    def state(self) -> dict:
        self.frame += 1
        elapsed = self.frame / 100
        common = {"valid": True, "reason": None, "age_s": 0.01, "received": time.monotonic(),
                  "source_time": 100.0 + elapsed, "frames": self.frame,
                  "quaternion_xyzw": [0.0, 0.0, 0.0, 1.0]}
        return {"trackers": {
            "Chaser": {**common, "position_raw": [1.0, 2.0, 3.0]},
            "Target": {**common, "position_raw": [2.0 + 0.02 * elapsed, 2.0, 3.0]},
        }}


@pytest.fixture
def node(tmp_path: Path, monkeypatch, request):
    # These integration tests exercise the UI and node, not real-time scheduling.
    # The C++ safety_time_test covers the production timestamp uncertainty bound.
    monkeypatch.setitem(REMOTE_TIMING, "clock_skew_s", 0.5)
    acquire_bridge = Bridge.acquire

    def acquire(bridge, period_s=1.0, timeout_s=3.0):
        return acquire_bridge(bridge, period_s=period_s, timeout_s=timeout_s)

    monkeypatch.setattr(Bridge, "acquire", acquire)
    profile = copy.deepcopy(SIMULATOR)
    for axis, value in zip("xyz", START):
        profile["axes"][axis]["start"] = value
    rail = Node(SimBackend(validate(profile), True), Settings(poll_s=0.05), mocap=getattr(request, "param", None))
    (tmp_path / "users.json").write_text(json.dumps({"alice": "a" * 40}))
    server = NodeServer(("127.0.0.1", 0), rail, UserStore(tmp_path / "users.json"))
    rail.start()
    thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
    thread.start()
    connection = tmp_path / "connection.json"
    connection.write_text(json.dumps({"url": f"http://127.0.0.1:{server.server_address[1]}", "token": "a" * 40}))
    yield connection, rail
    server.shutdown()
    rail.close()
    server.server_close()


def pos(reply: str) -> list[float]:
    words = reply.split()
    assert words[0] == "POS" and len(words) == 11, reply
    return [float(w) for w in words[1:]]


def test_the_bridge_reads_commands_and_holds(node):
    connection, rail = node
    bridge = Bridge(connect(connection))
    bridge.acquire()
    values = pos(bridge.answer(["READ"]))
    assert values[:3] == pytest.approx(START) and values[3:6] == values[:3]
    assert 0 <= values[6] < 0.5 and values[9] == 0
    assert bridge.answer("SEND 0 18.1 0.03 -0.02 0.1 0 0".split()) == "ACK 0"
    assert rail.snapshot()["target"]["x"] == pytest.approx(18.1)
    assert rail.snapshot()["speed"]["y"] == pytest.approx(SPEED_FLOOR * rail.axes["y"].max_speed)
    assert rail.snapshot()["speed"]["x"] == pytest.approx(0.1)
    assert bridge.answer(["HOLD"]) == "OK"
    assert rail.snapshot()["control"] is None
    bridge.close()


@pytest.mark.parametrize("node", [FakeMocap()], indirect=True)
def test_each_read_logs_the_encoders_and_mocap_poses(node, tmp_path):
    connection, _ = node
    bridge = Bridge(connect(connection))
    bridge.acquire()
    bridge.record(tmp_path / "sensors.csv")
    frames = [pos(bridge.answer(["READ"]))[8] for _ in range(2)]
    bridge.close()
    with (tmp_path / "sensors.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    assert [float(r["frame_id"]) for r in rows] == frames
    row = rows[0]
    assert [float(row[f"enc_{a}"]) for a in "xyz"] == pytest.approx(START)
    assert float(row["t_encoder"]) <= float(row["t_node"])
    assert row["Chaser_valid"] == "1" and float(row["Chaser_t_source"]) == 100.0
    assert [float(row[f"Chaser_{f}"]) for f in ("px", "py", "pz", "qw", "rail_x")] == [1, 2, 3, 1, 18]
    assert row["Target_valid"] == "0" and row["Target_px"] == "" and row["Target_rail_x"] == ""
    assert row["Target_reason"] == "no pose received" and row["Chaser_frames"] == "3"


@pytest.mark.parametrize("node", [FakeMocap()], indirect=True)
def test_stale_and_unmapped_mocap_keeps_the_encoder_log(node, tmp_path, monkeypatch):
    connection, rail = node
    state = rail.mocap.state()
    pose = state["trackers"]["Chaser"]
    pose.update(valid=False, reason="disconnected", age_s=2.0)
    pose.pop("rail")
    monkeypatch.setattr(rail.mocap, "state", lambda: state)
    bridge = Bridge(connect(connection))
    bridge.acquire()
    bridge.record(tmp_path / "sensors.csv")
    pos(bridge.answer(["READ"]))
    bridge.close()
    with (tmp_path / "sensors.csv").open(newline="") as stream:
        row, = csv.DictReader(stream)
    assert [float(row[f"enc_{a}"]) for a in "xyz"] == pytest.approx(START)
    assert row["Chaser_valid"] == "0" and row["Chaser_reason"] == "disconnected"
    assert float(row["Chaser_age_s"]) == 2.0 and float(row["Chaser_px"]) == 1.0
    assert all(row[f"Chaser_rail_{a}"] == "" for a in "xyz")


@pytest.mark.parametrize("node", [FakeMocap()], indirect=True)
def test_sensor_write_failure_preserves_samples_and_does_not_stop_control(node, tmp_path, monkeypatch):
    connection, rail = node
    messages = []
    bridge = Bridge(connect(connection), log=messages.append)
    bridge.acquire()
    path = tmp_path / "sensors.csv"
    bridge.record(path)
    pos(bridge.answer(["READ"]))
    recorded = path.read_bytes()

    def full_disk(self, state):
        raise OSError("disk full")

    monkeypatch.setattr(SensorLog, "write", full_disk)
    assert pos(bridge.answer(["READ"]))[-1] == 0
    assert pos(bridge.answer(["READ"]))[-1] == 0
    assert rail.snapshot()["control"] is not None
    assert messages == ["sensor log stopped: disk full"]
    assert bridge.describe()["sensor_recording"] == {"rows_written": 1, "write_error": "OSError"}
    bridge.close()
    assert path.read_bytes() == recorded


@pytest.mark.parametrize("node", [FakeMocap()], indirect=True)
def test_closing_during_a_read_does_not_reopen_or_truncate_the_log(node, tmp_path, monkeypatch):
    connection, _ = node
    bridge = Bridge(connect(connection))
    bridge.acquire()
    path = tmp_path / "sensors.csv"
    bridge.record(path)
    pos(bridge.answer(["READ"]))
    recorded = path.read_bytes()
    state = bridge.node.state(fresh=True)

    def close_before_reply(fresh=False):
        bridge.close()
        return state

    monkeypatch.setattr(bridge.node, "state", close_before_reply)
    assert pos(bridge.answer(["READ"]))[-1] == 1
    assert path.read_bytes() == recorded


def test_a_node_without_mocap_still_records_encoders(node, tmp_path):
    connection, _ = node
    bridge = Bridge(connect(connection))
    bridge.acquire()
    bridge.record(tmp_path / "sensors.csv")
    pos(bridge.answer(["READ"]))
    bridge.close()
    with (tmp_path / "sensors.csv").open(newline="") as stream:
        row, = csv.DictReader(stream)
    assert set(row) == {"frame_id", "t_node", "t_encoder", "enc_x", "enc_y", "enc_z"}
    assert [float(row[f"enc_{a}"]) for a in "xyz"] == pytest.approx(START)
    assert float(row["t_encoder"]) <= float(row["t_node"])


def test_a_simulated_axis_runs_at_the_commanded_speed_and_stops_at_the_target():
    axis = SimAxis(0.28, 10.0)
    assert axis.at(12.0) == 0.28
    axis.command(0.29, 0.004, 10.0)
    assert axis.at(11.0) == pytest.approx(0.284) and axis.at(20.0) == pytest.approx(0.29)
    axis.command(0.27, 0.002, 11.0)
    assert axis.at(12.0) == pytest.approx(0.282) and axis.at(30.0) == pytest.approx(0.27)


def test_a_simulated_axis_stays_on_the_rail_and_moves_in_the_bridge(node):
    connection, rail = node
    bridge = Bridge(connect(connection), simulated=("z",))
    bridge.acquire()
    assert rail.snapshot()["control"]["axes"] == ["x", "y"]
    assert bridge.answer("SEND 0 18.1 0.03 -0.01 0.1 0 0.01".split()) == "ACK 0"
    assert "z" not in rail.snapshot()["target"]
    time.sleep(0.3)
    values = pos(bridge.answer(["READ"]))
    assert values[2] == pytest.approx(-0.02 + 0.01 * 0.3, abs=0.002) and values[5] == values[2]
    assert bridge.answer("SEND 1 18.1 0.03 -0.01 0.1 0 0.01".split()) == "ACK 0"
    assert rail.snapshot()["position"]["z"] == pytest.approx(START[2])
    assert bridge.describe()["simulated_axes"] == ["z"]
    assert bridge.describe()["simulated_start"] == {"z": START[2]}
    bridge.close()


def test_a_stop_reaches_the_node_at_once_and_rail_main_on_its_next_request(node):
    connection, rail = node
    bridge = Bridge(connect(connection))
    bridge.acquire()
    bridge.answer("SEND 0 18.2 0.03 -0.02 0.2 0 0".split())
    bridge.stop()
    assert rail.snapshot()["reason"] == "operator_stop:alice"
    assert pos(bridge.answer(["READ"]))[9] == 1
    node_stop = bridge.describe()["node_stop"]
    assert node_stop["reason"] == "operator_stop:alice" and node_stop["fault"] is None
    assert node_stop["frame_id"] > 0
    assert bridge.answer("SEND 1 18.3 0.03 -0.02 0.2 0 0".split()) == "ACK 1"
    bridge.close()


def test_errors_are_reported_as_lines(node):
    connection, _ = node
    bridge = Bridge(connect(connection))
    bridge.acquire()
    assert bridge.answer("SEND 0 99 0 0 0.1 0 0".split()).startswith("ERR x target 99 is outside")
    assert bridge.answer(["NOPE"]) == "ERR unknown request"
    bridge.close()


def test_move_runs_one_waypoint_and_releases(node):
    connection, rail = node
    assert move(connect(connection), {"x": 18.05}, 0.2, threading.Event()) == "completed"
    state = rail.snapshot()
    assert state["position"]["x"] == pytest.approx(18.05, abs=0.001) and state["control"] is None


@pytest.mark.skipif(find_build(ROOT).rail_main is None, reason="rail_main is not built")
@pytest.mark.parametrize("node", [FakeMocap()], indirect=True)
def test_rail_main_runs_through_the_bridge(node, tmp_path):
    connection, rail = node
    bridge = Bridge(connect(connection))
    bridge.acquire()
    bridge.record(tmp_path / "run" / "sensors.csv")
    bridge.start()
    override = tmp_path / "remote.ini"
    override.write_text(remote_override(3))
    model = ROOT / "policies" / MODEL_ID
    result = subprocess.run([str(find_build(ROOT).rail_main), "--config", str(ROOT / "configs" / "rail.ini"),
                             "--config", str(override), "--model-dir", str(model), "--bridge", str(bridge.port),
                             "--experiment-dir", str(tmp_path / "run"), "--log", str(tmp_path / "run.csv")],
                            cwd=ROOT, capture_output=True, text=True, timeout=60)
    assert bridge.finished.wait(5)
    bridge.close()
    summary = json.loads((tmp_path / "run" / "summary.json").read_text())
    assert summary["reason"] == "MAX_STEPS", (summary, result.stdout, result.stderr)
    assert json.loads((tmp_path / "run" / "metadata.json").read_text())["hardware"] is True
    state = rail.snapshot()
    assert state["control"] is None and state["position"]["x"] != pytest.approx(START[0], abs=1e-6)
    samples, trajectory = assert_sensor_alignment(tmp_path / "run")
    assert len(samples) == 4  # initialization plus three control reads
    assert len(trajectory) == 4
    assert trajectory[-1]["reason"] == "MAX_STEPS" and trajectory[-1]["frame_id"] == "-1"


def assert_sensor_alignment(directory, mocap=True):
    with (directory / "sensors.csv").open(newline="", encoding="utf-8") as stream:
        samples = list(csv.DictReader(stream))
    with (directory / "trajectory.csv").open(newline="", encoding="utf-8") as stream:
        trajectory = list(csv.DictReader(stream))
    logged = {row["frame_id"]: row for row in samples}
    measured = [row for row in trajectory if int(row["frame_id"]) >= 0]
    assert samples and measured
    assert all(int(row["frame_id"]) >= 0 and None not in row and None not in row.values() for row in samples)
    for row in measured:
        sample = logged[row["frame_id"]]
        for axis in "xyz":
            assert float(sample[f"enc_{axis}"]) == pytest.approx(float(row[f"enc_{axis}"]), abs=1e-6)
    if mocap:
        assert all(row["Chaser_valid"] == "1" and row["Chaser_qw"] == "1.0" for row in samples)
    return samples, trajectory


def test_connection_lookup(tmp_path, monkeypatch):
    monkeypatch.setenv("RVDLAB_HOME", str(tmp_path))
    monkeypatch.delenv("RVDLAB_NODE", raising=False)
    assert connection_path() is None
    (tmp_path / "node").mkdir()
    (tmp_path / "node" / "connection.json").write_text("{}")
    assert connection_path() == tmp_path / "node" / "connection.json"
    monkeypatch.setenv("RVDLAB_NODE", str(tmp_path / "other.json"))
    assert connection_path() == tmp_path / "other.json"
    assert connection_path(Path("given.json")) == Path("given.json")


async def settle(pilot, condition, seconds: float = 30.0) -> None:
    for _ in range(int(seconds * 10)):
        await pilot.pause(0.1)
        if condition():
            return
    raise AssertionError("condition not reached")


def shown(widget) -> str:
    console = Console(width=200, file=io.StringIO(), record=True)
    console.print(widget.content)
    return console.export_text()


async def confirm(pilot, app) -> None:
    await settle(pilot, lambda: type(app.screen).__name__ == "ConfirmModal")
    app.screen.query_one("#confirm-yes", Button).press()
    await pilot.pause()


async def test_motion_control_shows_the_node_and_moves_the_rail(node, tmp_path, profiles):
    connection, rail = node
    app = RvdLabApp(root=ROOT, experiments=tmp_path / "experiments", profiles=profiles, node=connection)
    async with app.run_test(size=(140, 60)) as pilot:
        await pilot.press("2", "enter")
        screen = app.screen
        await settle(pilot, lambda: "simulator" in shown(screen.query_one("#node-view", Static)))
        screen.query_one("#by-x", Input).value = "0.01"
        screen.query_one("#move-speed", Input).value = "0.1"
        screen.query_one("#node-move-by", Button).press()
        await confirm(pilot, app)
        await settle(pilot, lambda: "move completed" in shown(screen.query_one("#node-message", Static)))
        state = rail.snapshot()
        assert state["position"]["x"] == pytest.approx(START[0] + 0.01, abs=0.001) and state["control"] is None


@pytest.fixture
def platform_node(tmp_path: Path):
    profile = copy.deepcopy(SIMULATOR)
    profile["axes"]["pitch"] = {"minimum": -0.4, "maximum": 0.2, "max_speed": 0.1, "acceleration": 1.0,
                                "tolerance": 0.002, "resolution": 0.001, "start": 0.18, "hold": True,
                                "park": 0.18, "park_speed": 0.05}
    rail = Node(SimBackend(validate(profile), True), Settings(poll_s=0.05))
    (tmp_path / "users.json").write_text(json.dumps({"alice": "a" * 40}))
    server = NodeServer(("127.0.0.1", 0), rail, UserStore(tmp_path / "users.json"))
    rail.start()
    thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
    thread.start()
    connection = tmp_path / "connection.json"
    connection.write_text(json.dumps({"url": f"http://127.0.0.1:{server.server_address[1]}", "token": "a" * 40}))
    yield connection, rail
    server.shutdown()
    rail.backend.stuck.add("pitch")  # no park at shutdown, the test only checks the screen
    rail.close()
    server.server_close()


async def test_motion_control_levels_parks_and_resets(platform_node, tmp_path, profiles):
    connection, rail = platform_node
    app = RvdLabApp(root=ROOT, experiments=tmp_path / "experiments", profiles=profiles, node=connection)
    async with app.run_test(size=(140, 70)) as pilot:
        await pilot.press("2", "enter")
        screen = app.screen
        message = screen.query_one("#node-message", Static)
        await settle(pilot, lambda: "pitch" in shown(screen.query_one("#node-view", Static)))
        screen.query_one("#node-level", Button).press()
        await confirm(pilot, app)
        await settle(pilot, lambda: "level completed" in shown(message))
        assert rail.snapshot()["position"]["pitch"] == pytest.approx(0.0, abs=0.002)
        assert rail.snapshot()["state"] == "holding"
        rail.backend.fail_reads = 10**6
        await settle(pilot, lambda: rail.snapshot()["fault"])
        rail.backend.fail_reads = 0
        await settle(pilot, lambda: "FEEDBACK_LOST" in shown(screen.query_one("#node-view", Static)))
        screen.query_one("#node-reset", Button).press()
        await confirm(pilot, app)
        await settle(pilot, lambda: "reset" in shown(message) and rail.snapshot()["fault"] is None)
        assert rail.backend.armed == {"pitch"}
        screen.query_one("#node-park", Button).press()
        await confirm(pilot, app)
        await settle(pilot, lambda: "park parked and released" in shown(message))
        state = rail.snapshot()
        assert state["position"]["pitch"] == pytest.approx(0.18, abs=0.002) and state["state"] == "idle"


async def test_rendezvous_offers_the_node_and_stops_the_rail(node, tmp_path, profiles):
    connection, rail = node
    app = RvdLabApp(root=ROOT, experiments=tmp_path / "experiments", profiles=profiles, node=connection)
    async with app.run_test(size=(140, 60)) as pilot:
        await pilot.press("3", "enter")
        screen = app.screen
        screen.query_one("#target", Select).value = "node"
        await pilot.pause()
        assert screen.query_one("#mode", Select).disabled and not screen.query_one("#to-start", Button).disabled
        await pilot.press("f9")
        await settle(pilot, lambda: rail.snapshot()["reason"] == "operator_stop:alice")


@pytest.mark.skipif(find_build(ROOT).rail_main is None, reason="rail_main is not built")
@pytest.mark.parametrize("node", [None, FakeMocap(), MovingMocap()], indirect=True)
async def test_a_run_on_the_node_ends_with_the_rail_released(node, tmp_path, profiles):
    connection, rail = node
    app = RvdLabApp(root=ROOT, experiments=tmp_path / "experiments", profiles=profiles, node=connection)
    async with app.run_test(size=(140, 60)) as pilot:
        await pilot.press("3", "enter")
        screen = app.screen
        screen.query_one("#target", Select).value = "node"
        screen.query_one("#max-steps", Input).value = "2"
        await pilot.press("f5")
        await settle(pilot, lambda: type(app.screen).__name__ == "ConfirmModal")
        assert not app.has_class("rail-control-active")
        await confirm(pilot, app)
        await settle(pilot, lambda: app.has_class("rail-control-active"))
        await settle(pilot, lambda: screen.outcome is not None, 60)
        assert screen.outcome[0] == "LIMIT_REACHED", screen.outcome
        assert rail.snapshot()["control"] is None and screen.bridge is None
        assert not app.has_class("rail-control-active")
        samples, _ = assert_sensor_alignment(screen.experiment, mocap=rail.mocap is not None)
        assert len(samples) == 3
        assert screen.encoder_speed.value is not None
        assert "Rail encoder" in shown(screen.query_one("#run-status", Static))
        if isinstance(rail.mocap, MovingMocap):
            assert screen.mocap_speed.value == pytest.approx(0.02)
            assert screen.mocap_speed.components == pytest.approx((0.02, 0.0, 0.0))
            assert "Mocap raw rel." in shown(screen.query_one("#run-status", Static))
        else:
            assert screen.mocap_speed.value is None


@pytest.mark.skipif(find_build(ROOT).rail_main is None, reason="rail_main is not built")
async def test_a_run_with_z_simulated_leaves_the_rail_z_alone(node, tmp_path, profiles):
    connection, rail = node
    app = RvdLabApp(root=ROOT, experiments=tmp_path / "experiments", profiles=profiles, node=connection)
    async with app.run_test(size=(140, 60)) as pilot:
        await pilot.press("3", "enter")
        screen = app.screen
        screen.query_one("#target", Select).value = "node-xy"
        screen.query_one("#max-steps", Input).value = "3"
        screen.query_one("#start-x", Input).value = "18.01"
        screen.query_one("#start-z", Input).value = "0.1"
        await pilot.pause()
        assert "z simulated" in str(screen.query_one("#run-context", Static).render())
        screen.query_one("#to-start", Button).press()
        await settle(pilot, lambda: type(app.screen).__name__ == "ConfirmModal")
        confirmation = " ".join(shown(widget) for widget in app.screen.query(Static))
        assert "x=18.0100 m" in confirmation and "z=" not in confirmation
        await confirm(pilot, app)
        await settle(pilot, lambda: (rail.snapshot().get("job") or {}).get("status") == "completed"
                     and rail.snapshot()["control"] is None)
        positioned_x = rail.snapshot()["position"]["x"]
        assert positioned_x == pytest.approx(18.01, abs=0.001)
        assert rail.snapshot()["position"]["z"] == pytest.approx(START[2])
        await pilot.press("f5")
        await confirm(pilot, app)
        await settle(pilot, lambda: app.has_class("rail-control-active"))
        await settle(pilot, lambda: screen.outcome is not None, 60)
        assert screen.outcome[0] == "LIMIT_REACHED", screen.outcome
        assert not app.has_class("rail-control-active")
        state = rail.snapshot()
        assert state["control"] is None and state["position"]["z"] == pytest.approx(START[2])
        assert state["position"]["x"] != pytest.approx(positioned_x, abs=1e-6)
        note = json.loads(next((tmp_path / "experiments").glob("*/rail_node.json")).read_text())
        assert note["simulated_axes"] == ["z"] and set(note["speed_floor_m_s"]) == {"x", "y"}
        assert verify_run(screen.experiment).source == "node-bridge"
        assert note["initial_position_m"]["z"] == pytest.approx(START[2])
        assert note["simulated_start"] == {"z": START[2]}
        with (screen.experiment / "sensors.csv").open(newline="") as stream:
            samples = list(csv.DictReader(stream))
        assert all(float(r["enc_z"]) == pytest.approx(START[2]) for r in samples)
        assert screen.encoder_speed.value is not None


@pytest.mark.skipif(find_build(ROOT).rail_main is None, reason="rail_main is not built")
@pytest.mark.parametrize("node", [FakeMocap()], indirect=True)
async def test_stopping_a_node_run_clears_the_control_border(node, tmp_path, profiles):
    connection, rail = node
    app = RvdLabApp(root=ROOT, experiments=tmp_path / "experiments", profiles=profiles, node=connection)
    async with app.run_test(size=(140, 60)) as pilot:
        await pilot.press("3", "enter")
        screen = app.screen
        screen.query_one("#target", Select).value = "node"
        screen.query_one("#max-steps", Input).value = "100"
        await pilot.press("f5")
        await confirm(pilot, app)
        await settle(pilot, lambda: app.has_class("rail-control-active") and screen.process is not None)
        await settle(pilot, lambda: screen.last_row is not None)
        await pilot.press("f6")
        await settle(pilot, lambda: screen.outcome is not None)
        assert screen.outcome[0] == "INTERRUPTED"
        assert rail.snapshot()["control"] is None and screen.bridge is None
        assert not app.has_class("rail-control-active")
        assert_sensor_alignment(screen.experiment)


@pytest.mark.skipif(find_build(ROOT).rail_main is None, reason="rail_main is not built")
async def test_node_fault_keeps_flashing_after_model_exit(node, tmp_path, profiles, monkeypatch):
    connection, rail = node
    start = Bridge.start

    def start_without_feedback(bridge):
        # The lease is already acquired. Fail the model's first read instead of
        # racing its startup and safety deadlines while waiting for a UI frame.
        rail.backend.fail_reads = 10**6
        start(bridge)

    monkeypatch.setattr(Bridge, "start", start_without_feedback)
    app = RvdLabApp(root=ROOT, experiments=tmp_path / "experiments", profiles=profiles, node=connection)
    async with app.run_test(size=(140, 60)) as pilot:
        await pilot.press("3", "enter")
        screen = app.screen
        screen.query_one("#target", Select).value = "node"
        screen.query_one("#max-steps", Input).value = "100"
        await pilot.press("f5")
        await confirm(pilot, app)
        await settle(pilot, lambda: app.rail_control_state == "fault")
        await settle(pilot, lambda: screen.outcome is not None)
        assert screen.outcome == ("FAULT", "READ_FAILED"), screen.outcome
        assert screen.bridge is None and rail.snapshot()["control"] is None
        assert app.rail_control_state == "fault"


def test_bridge_reports_stop_and_release_failures(node, monkeypatch):
    connection, rail = node
    faults = []
    bridge = Bridge(connect(connection), on_fault=lambda: faults.append("fault"))
    bridge.acquire()

    def disconnected():
        raise OSError("connection lost")

    try:
        with monkeypatch.context() as patch:
            patch.setattr(bridge.node, "stop", disconnected)
            bridge.stop()
            assert faults == ["fault"]
            patch.setattr(bridge.node, "release", disconnected)
            bridge.close()
            assert faults == ["fault", "fault"]
    finally:
        bridge.close()
    assert rail.snapshot()["control"] is None
