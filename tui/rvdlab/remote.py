"""Runs on a rail node: the user's connection, manual moves, and the bridge that relays rail_main to the node."""

from __future__ import annotations

import copy
import csv
import math
import os
import re
import socket
import threading
import time
from pathlib import Path
from typing import Any, Callable

from .axis_sources import AXES, LEGACY_SPEED_FLOOR, AxisSources
from .command_log import CommandLog
from .config import RailConfig
from .node_evidence import SIMULATORS, check_profile, node_axis_execution
# A run through the network and a PLC needs looser timing than a simulated one; rail_main still checks them.
REMOTE_TIMING = {"clock_skew_s": 0.1, "communication_timeout_s": 0.8, "measurement_late_s": 0.5}
# A pulse axis started at a crawl keeps the crawl's acceleration for the rest of the move, so commands to the
# rail never carry less than this fraction of the axis speed limit.
SPEED_FLOOR = LEGACY_SPEED_FLOOR
BRIDGE_CLOCK_MARGIN_S = 0.016


class SimAxis:
    """An axis the bridge integrates itself: it runs at the commanded speed and stops at the target."""

    def __init__(self, position: float, now: float) -> None:
        self.position, self.target, self.speed, self.since = position, position, 0.0, now

    def at(self, now: float) -> float:
        step = self.speed * max(0.0, now - self.since)
        gap = self.target - self.position
        return self.target if abs(gap) <= step else self.position + math.copysign(step, gap)

    def command(self, target: float, speed: float, now: float) -> None:
        self.position, self.target, self.speed, self.since = self.at(now), target, speed, now


class RemoteError(RuntimeError):
    pass


def connection_path(explicit: Path | None = None) -> Path | None:
    """--node, else $RVDLAB_NODE, else ~/.rvdlab/node/connection.json when present."""
    if explicit is not None:
        return Path(explicit).expanduser()
    if os.environ.get("RVDLAB_NODE"):
        return Path(os.environ["RVDLAB_NODE"]).expanduser()
    home = Path(os.environ.get("RVDLAB_HOME") or Path.home() / ".rvdlab").expanduser()
    path = home / "node" / "connection.json"
    return path if path.is_file() else None


def connect(path: Path) -> Any:
    try:
        from rvd_railnode.client import NodeClient
    except ImportError:
        raise RemoteError("the rail-node client is missing; reinstall rvd-railbench") from None
    return NodeClient.from_connection(path)


def remote_override(max_steps: int, timing: dict[str, float] | None = None) -> str:
    """Last --config file of a run on the node."""
    rail = "".join(f"{key} = {value}\n" for key, value in (REMOTE_TIMING if timing is None else timing).items())
    return f"[rail]\n{rail}[simulation]\nfast = false\nmax_steps = {max_steps}\n"


def move(node: Any, goal: dict[str, float], speed: dict[str, float] | float, cancel: threading.Event,
         progress: Callable[[dict[str, Any]], None] = lambda _: None) -> str:
    """One waypoint as a task under its own lease; the axes are released afterwards. Returns the job status."""
    node.acquire("task", list(goal), period_s=1.0)
    try:
        node.task([{"position": goal, "speed": speed}])
        while True:
            state = node.state()
            progress(state)
            job = state.get("job") or {}
            if job.get("status") != "running":
                return str(job.get("status", "lost"))
            if cancel.wait(0.2):
                node.stop()
                return "stopped"
    finally:
        node.release()


def held_axes(capabilities: dict[str, Any]) -> dict[str, dict[str, Any]]:
    """Axes the node keeps enabled when released, such as an attitude platform that would fall unpowered."""
    return {n: a for n, a in capabilities["axes"].items() if a.get("hold") and a.get("motion")}


def level(node: Any, cancel: threading.Event, progress: Callable[[dict[str, Any]], None] = lambda _: None) -> str:
    """Drives the held axes to zero at their park speed; the node keeps holding them there."""
    axes = held_axes(node.capabilities())
    if not axes:
        return "no held axes on this node"
    speed = {n: a.get("park_speed") or 0.2 * a["max_speed"] for n, a in axes.items()}
    return move(node, dict.fromkeys(axes, 0.0), speed, cancel, progress)


def park(node: Any, cancel: threading.Event, progress: Callable[[dict[str, Any]], None] = lambda _: None) -> str:
    """Drives the held axes to their park positions; the node releases them there."""
    reply = node.park()
    if not reply.get("axes"):
        return "nothing to park"
    while True:
        state = node.state()
        progress(state)
        job = state.get("job") or {}
        if job.get("id") != reply["task_id"] or job.get("status") != "running":
            break
        if cancel.wait(0.2):
            node.stop()
            return "stopped; the held axes keep holding"
    if job.get("id") == reply["task_id"] and job.get("status") == "completed":
        return "parked and released"
    return f"{job.get('status', 'lost')}: {job.get('reason') or state.get('fault') or state.get('reason')}"


TRACKER_FIELDS = ("valid", "age_s", "t_received", "t_source", "px", "py", "pz", "qx", "qy", "qz", "qw",
                  "rail_x", "rail_y", "rail_z", "reason", "frames")


class SensorLog:
    """One row per READ: the node's encoder sample and each mocap tracker's latest pose, joined to
    trajectory.csv by frame_id. t_* except t_source are on the node clock; t_source is the mocap clock."""

    def __init__(self, path: Path, trackers: list[str]) -> None:
        self.trackers = trackers
        self.stream = path.open("w", encoding="utf-8", newline="")
        try:
            self.writer = csv.writer(self.stream)
            self.writer.writerow(["frame_id", "t_node", "t_encoder", "enc_x", "enc_y", "enc_z"]
                                 + [f"{name}_{field}" for name in trackers for field in TRACKER_FIELDS])
            self.stream.flush()
        except Exception:
            self.stream.close()
            raise

    def write(self, state: dict[str, Any]) -> None:
        encoders = state["sensors"]["encoders"]
        poses = (state["sensors"].get("mocap") or {}).get("trackers", {})
        row = [encoders["seq"], state["server_time"], encoders["sample_time"], *(encoders["values"].get(a) for a in AXES)]
        for name in self.trackers:
            pose = poses.get(name) or {}
            if "position_raw" not in pose:
                row += [0] + [None] * (len(TRACKER_FIELDS) - 3) + [pose.get("reason"), pose.get("frames")]
                continue
            rail = pose.get("rail") or {}
            row += [int(pose["valid"]), pose["age_s"], pose["received"], pose["source_time"],
                    *pose["position_raw"], *pose["quaternion_xyzw"], *(rail.get(a) for a in AXES),
                    pose.get("reason"), pose.get("frames")]
        self.writer.writerow(row)
        self.stream.flush()

    def close(self) -> None:
        self.stream.close()


class Bridge:
    """Present three experiment coordinates to rail_main and lease only axes driven through the node."""

    external = False

    def __init__(self, node: Any, log: Callable[[str], None] = lambda _: None, simulated: tuple[str, ...] = (),
                 on_fault: Callable[[], None] = lambda: None, *, sources: AxisSources | None = None,
                 initial_positions: dict[str, float] | None = None, rail_config: RailConfig | None = None,
                 timing: dict[str, float] | None = None) -> None:
        self.node = node
        self.log = log
        self.on_fault = on_fault
        self.sources = sources if sources is not None else AxisSources.legacy(simulated)
        self.simulated, self.fixed, self.real = self.sources.simulated, self.sources.fixed, self.sources.physical
        self.initial_positions = None if initial_positions is None else dict(initial_positions)
        self.fixed_positions: dict[str, float] = {}
        self.rail_config = rail_config
        self.timing = dict(REMOTE_TIMING)
        if self.sources.path is not None and timing:
            self.timing.update(timing)
        self.preflight_clock_rtt_s: float | None = None
        self.period_s = 1.0
        self.last_velocity: dict[str, float] = {}
        self.latest_state: dict[str, Any] = {}
        self.node_stop: dict[str, Any] | None = None
        self.sim: dict[str, SimAxis] = {}
        self.simulated_start: dict[str, float] = {}
        self.floor: dict[str, float] = {}
        self.stop_event = threading.Event()
        self.finished = threading.Event()
        self.listener = socket.create_server(("127.0.0.1", 0))
        self.port = self.listener.getsockname()[1]
        self.axes: dict[str, Any] = {}
        self.node_backend = "unknown"
        self.driver_id: str | None = None
        self.driver_claim: str | None = None
        self.driver_evidence = "unknown"
        self.command_model = "unspecified"
        self.node_version: str | None = None
        self.node_profile: dict[str, Any] | None = None
        self.node_profile_sha256: str | None = None
        self.node_profile_status = "unavailable"
        self.initial_position_m: dict[str, float] | None = None
        self.trackers: list[str] = []
        self.sensor_path: Path | None = None
        self.sensor_log: SensorLog | None = None
        self.sensor_rows = 0
        self.sensor_error: str | None = None
        self.command_path: Path | None = None
        self.command_log: CommandLog | None = None
        self.command_rows = 0
        self.command_error: str | None = None
        self._sensor_lock = threading.RLock()
        self._released = threading.Lock()
        self._thread = threading.Thread(target=self._serve, name="rvdlab-bridge", daemon=True)

    def acquire(self, period_s: float = 1.0, timeout_s: float | None = None) -> None:
        caps = self.node.capabilities()
        self._capture_node(caps)
        if not caps["motion_enabled"]:
            raise RemoteError("the node is read-only; restart it with --allow-motion")
        frozen = [a for a in self.real if a not in caps["axes"] or not caps["axes"][a]["motion"]]
        if frozen:
            raise RemoteError(f"the node does not move {', '.join(frozen)}")
        self.axes = caps["axes"]
        self.trackers = list((caps.get("mocap") or {}).get("trackers", []))
        self.floor = self.sources.speed_floors(self.axes, external=self.external)
        supported_period = caps.get("period_s")
        maximum_timeout = caps.get("max_timeout_s", math.inf)
        if supported_period is not None and not supported_period[0] <= period_s <= supported_period[1]:
            raise RemoteError(f"control period {period_s:g} s is outside the node range {supported_period}")
        poll = caps.get("poll_s")
        if (self.external and period_s <= BRIDGE_CLOCK_MARGIN_S) or (poll is not None and poll > period_s):
            raise RemoteError(f"control period {period_s:g} s is too short for bridge timing or node polling")
        if timeout_s is None:
            timeout_s = min(maximum_timeout, 1.5 * period_s)
        if not math.isfinite(period_s) or not math.isfinite(timeout_s) or not 0 < period_s < timeout_s <= maximum_timeout:
            raise RemoteError("the node needs a positive period below the watchdog timeout and within its limits")
        if self.sources.path is not None:
            began = time.monotonic()
            self.node.clock()
            self.preflight_clock_rtt_s = time.monotonic() - began
            uncertainty = BRIDGE_CLOCK_MARGIN_S + self.preflight_clock_rtt_s / 2
            if uncertainty > self.timing["clock_skew_s"] or (self.external and uncertainty >= period_s):
                raise RemoteError(f"bridge clock uncertainty {uncertainty:g} s exceeds the configured timing budget")
            if self.preflight_clock_rtt_s > self.timing["communication_timeout_s"]:
                raise RemoteError("node clock round-trip exceeds the configured communication timeout")
        if self.rail_config or (self.initial_positions is None and self.simulated):
            self.latest_state = self.node.state(fresh=True)
            here = self.latest_state["position"]
        else:
            here = {}
        initial = (self.sources.initial_positions(here) if self.initial_positions is None
                   else dict(self.initial_positions))
        if set(initial) != set(self.simulated + self.fixed) or not all(math.isfinite(v) for v in initial.values()):
            raise RemoteError("the frozen start must contain a finite value for each nonphysical axis")
        if self.rail_config is not None:
            rail = self.rail_config
            for i, a in enumerate(AXES):
                start = here[a] if a in self.real else initial[a]
                if not rail.minimum_m[i] <= start <= rail.maximum_m[i]:
                    raise RemoteError(f"start of {a} is outside the configured rail envelope")
                if a in self.real and self.floor[a] > rail.velocity_m_s[i]:
                    raise RemoteError(f"speed floor for {a} exceeds the configured rail speed limit")
        self.simulated_start = {a: initial[a] for a in self.simulated}
        self.fixed_positions = {a: initial[a] for a in self.fixed}
        self.sources.validate_fixed(self.fixed_positions, dict.fromkeys(self.fixed, 0.0))
        now = time.monotonic()
        self.sim = {a: SimAxis(value, now) for a, value in self.simulated_start.items()}
        self.period_s = period_s
        self.last_velocity = dict.fromkeys(self.real, 0.0)
        self.node.acquire("stream", self.real, period_s=period_s, timeout_s=timeout_s)

    def _capture_node(self, caps: dict[str, Any]) -> None:
        backend = caps.get("backend")
        self.driver_id = self.driver_claim = None
        self.node_backend = self.driver_evidence = "unknown"
        self.command_model = "unspecified"
        conflict = False
        if "driver_id" in caps:
            try:
                from rvd_railnode.drivers import is_driver_name
                valid = is_driver_name(backend)
            except ImportError:  # The TUI can use an older node client installation.
                valid = backend in (*SIMULATORS, "modbus")
            conflict = not valid or backend != caps["driver_id"]
            if not conflict:
                self.node_backend = self.driver_id = backend
                if caps.get("driver_claim") in ("unknown", "physical", "simulated"):
                    self.driver_claim = caps["driver_claim"]
                if caps.get("driver_evidence") in ("unknown", "physical", "simulated"):
                    self.driver_evidence = caps["driver_evidence"]
        elif backend in ("modbus", "simulator"):
            self.node_backend = backend
            self.driver_evidence = "physical" if backend == "modbus" else "simulated"
        version = caps.get("version")
        version_format = r"\d+(?:\.\d+){1,3}(?:(?:a|b|rc|\.post|\.dev)\d+)?"
        self.node_version = version if isinstance(version, str) and re.fullmatch(version_format, version) else None
        self.node_profile = self.node_profile_sha256 = None
        self.node_profile_status = "unavailable"
        self.initial_position_m = None
        if conflict:
            self.node_profile_status = "invalid"
            return
        model = caps.get("command_model")
        if model in ("independent-position", "coordinated-position"):
            self.command_model = model
        snapshot, digest = caps.get("node_profile"), caps.get("node_profile_sha256")
        self.node_profile_status = check_profile(snapshot, digest, self.node_backend)
        if self.node_profile_status == "verified":
            self.node_profile, self.node_profile_sha256 = copy.deepcopy(snapshot), digest

    def _node_execution(self, axis: str) -> str:
        return node_axis_execution(axis, self.node_backend, self.driver_id, self.driver_claim, self.driver_evidence,
                                   self.node_profile_status, self.node_profile)

    @property
    def node_encoder_evidence(self) -> str:
        """Classify the raw XYZ node channels, including encoders recorded on an unleased axis."""
        kinds = {self._node_execution(axis) for axis in AXES if axis in self.axes}
        return kinds.pop() if len(kinds) == 1 else "unknown"

    def _axis_provenance(self, axis: str) -> dict[str, str]:
        if axis in self.simulated:
            return {"execution": "simulated", "backend": "bridge-simulator", "feedback": "bridge-simulator"}
        if axis in self.fixed:
            return {"execution": "fixed", "backend": "fixed", "feedback": "constant"}
        execution = self._node_execution(axis)
        backend = "node-simulator" if self.node_backend == "simulator" else self.node_backend
        feedback = {"physical": "encoder", "simulated": "node-simulator", "unknown": "unknown"}[execution]
        return {"execution": execution, "backend": backend, "feedback": feedback}

    def describe(self) -> dict[str, Any]:
        sources = self.sources.describe()
        provenance = {axis: self._axis_provenance(axis) for axis in AXES}
        basis = "reported_node_backend" if self.driver_id is None else "reported_driver_and_site_declarations"
        return {"axis_sources": sources, "node_backend": self.node_backend, "evidence_basis": basis,
                "driver_id": self.driver_id, "driver_claim": self.driver_claim, "driver_evidence": self.driver_evidence,
                "command_model": self.command_model,
                "timing_s": self.timing.copy(), "preflight_clock_rtt_s": self.preflight_clock_rtt_s,
                "axis_evidence": {axis: details["execution"] for axis, details in provenance.items()},
                "simulated_axes": list(self.simulated),
                "simulated_start": dict(self.simulated_start),
                "simulated_model": "commanded speed, stops at the target" if self.sim else None,
                "speed_floor_m_s": self.floor,
                "node_version": self.node_version,
                "node_profile": copy.deepcopy(self.node_profile), "node_profile_sha256": self.node_profile_sha256,
                "node_profile_status": self.node_profile_status, "initial_position_m": copy.copy(self.initial_position_m),
                "sensor_recording": {"rows_written": self.sensor_rows, "write_error": self.sensor_error},
                "command_recording": {"rows_written": self.command_rows, "write_error": self.command_error},
                "axis_provenance": provenance, **({"node_stop": self.node_stop} if self.node_stop else {})}

    def record(self, path: Path) -> None:
        """Opens the sensor log on the first READ, when rail_main has created the experiment directory."""
        with self._sensor_lock:
            if not self.stop_event.is_set():
                self.sensor_path = path
                self.command_path = path.with_name("bridge_commands.csv")

    def start(self) -> None:
        self._thread.start()

    def stop(self) -> None:
        """Stops the rail at once; rail_main learns of it on its next request."""
        self.stop_event.set()
        try:
            self.node.stop()
        except Exception as exc:  # the node may be unreachable; rail_main still stops on its next exchange
            self.log(f"stop request failed: {exc}")
            self.on_fault()

    def close(self) -> None:
        self.stop_event.set()
        self._close_log()
        try:
            self.listener.close()
        except OSError:
            pass
        if self._thread.is_alive():
            self._thread.join(5)
        self._release()
        self._close_log()

    def _record(self, state: dict[str, Any]) -> None:
        error = None
        with self._sensor_lock:
            if self.sensor_path is None:
                return
            try:
                if self.sensor_log is None:
                    self.sensor_log = SensorLog(self.sensor_path, self.trackers)
                self.sensor_log.write(state)
                self.sensor_rows += 1
            except Exception as exc:  # logging must never stop a run
                self.sensor_error = type(exc).__name__
                error = f"sensor log stopped: {exc}"
                self.sensor_path = None
                if self.sensor_log is not None:
                    try:
                        self.sensor_log.close()
                    except OSError:
                        pass
                    self.sensor_log = None
        if error is not None:
            self.log(error)

    def _close_log(self) -> None:
        with self._sensor_lock:
            self.sensor_path = self.command_path = None
            for log in (self.sensor_log, self.command_log):
                if log is not None:
                    try:
                        log.close()
                    except OSError as exc:
                        if log is self.sensor_log:
                            self.sensor_error = type(exc).__name__
                        else:
                            self.command_error = type(exc).__name__
            self.sensor_log = self.command_log = None

    def _record_command(self, step: int, status: str, detail: str, values: list[float],
                        targets: dict[str, float], speeds: dict[str, float], ack: dict[str, Any]) -> None:
        with self._sensor_lock:
            if self.command_path is None:
                return
            try:
                if self.command_log is None:
                    self.command_log = CommandLog(self.command_path)
                self.command_log.write(step, status, detail, values, targets, speeds, ack)
                self.command_rows += 1
            except (OSError, ValueError) as exc:
                self.command_error = type(exc).__name__
                self.command_path = None
                self.log(f"command log stopped: {exc}")

    def _release(self) -> None:
        with self._released:
            if self.node.lease is not None:
                try:
                    self.node.release()
                except Exception as exc:
                    self.log(f"release failed, the node lease will expire: {exc}")
                    self.on_fault()

    def _serve(self) -> None:
        try:
            self.listener.settimeout(60)
            connection, _ = self.listener.accept()
        except OSError:
            self._release()
            self.finished.set()
            return
        try:
            with connection, connection.makefile("rw", encoding="ascii", newline="\n") as stream:
                for line in stream:
                    stream.write(self.answer(line.split()) + "\n")
                    stream.flush()
        except OSError:
            pass
        finally:
            self._release()
            self._close_log()
            self.finished.set()

    def answer(self, words: list[str]) -> str:
        try:
            if words == ["READ"]:
                return self._read()
            if len(words) == 8 and words[0] == "SEND":
                return self._send(int(words[1]), [float(w) for w in words[2:]])
            if words == ["HOLD"]:
                self._release()
                return "OK"
            return "ERR unknown request"
        except Exception as exc:
            self.on_fault()
            return f"ERR {exc}".replace("\n", " ")

    def _read(self) -> str:
        begin = time.monotonic()
        self.node.clock()
        rtt = time.monotonic() - begin
        state = self.node.state(fresh=True)
        encoders = state["sensors"]["encoders"]
        if self.node_stop is None and (state["control"] is None or state["fault"]):
            self.node_stop = {"reason": state["reason"], "fault": state["fault"], "frame_id": encoders["seq"]}
        if not encoders["ok"] or encoders["sample_time"] is None:
            self.on_fault()
            return f"ERR encoders: {encoders['error']}"
        self.latest_state = state
        self._record(state)
        stop = self.stop_event.is_set() or state["control"] is None or bool(state["fault"])
        if state["fault"] or (stop and not self.stop_event.is_set()):
            self.on_fault()
        if stop and not self.stop_event.is_set():
            self.log(f"the node ended control: {state['fault'] or state['reason']}")
        age = state["server_time"] - encoders["sample_time"] + rtt / 2
        now = time.monotonic()
        here = {a: state["position"][a] for a in self.real}
        here.update(self.fixed_positions)
        here.update({a: axis.at(now) for a, axis in self.sim.items()})
        if not stop and self.initial_position_m is None and all(math.isfinite(v) for v in here.values()):
            self.initial_position_m = dict(here)
        position = " ".join(f"{here[a]:.9f}" for a in AXES)
        # The node clock may tick in 15.6 ms steps (Windows, Python < 3.13).
        uncertainty = rtt / 2 + BRIDGE_CLOCK_MARGIN_S
        return f"POS {position} {position} {age:.6f} {uncertainty:.6f} {encoders['seq']} {int(stop)}"

    def _dispatch_parameters(self, targets: dict[str, float], velocity: dict[str, float],
                             remaining: float | None) -> tuple[dict[str, float], dict[str, float]]:
        speeds = {a: abs(velocity[a]) for a in self.real}
        for a, speed in speeds.items():
            floor = self.floor[a]
            if speed >= floor:
                continue
            if self.sources.path is None and not self.external:
                speeds[a] = floor
                continue
            if speed == 0:
                position = self.latest_state.get("position", {}).get(a)
                if position is not None:
                    previous = self.latest_state.get("target", {}).get(a, position)
                    if max(abs(targets[a] - position), abs(previous - position)) <= self.axes[a]["resolution"] / 4:
                        speeds[a] = self.axes[a]["min_speed"]
                        continue
                raise RemoteError(f"{a} cannot use zero speed before reaching its target")
            raise RemoteError(f"{a} speed is below the configured minimum of {floor:g} m/s")
        return speeds, {}

    def _send(self, step: int, values: list[float], remaining: float | None = None) -> str:
        status, detail = "rejected", ""
        sent_target: dict[str, float] = {}
        sent_speed: dict[str, float] = {}
        ack: dict[str, Any] = {}
        try:
            if self.stop_event.is_set() or self.node.lease is None:
                status = "stopped"
                return "ACK 1"
            if not all(math.isfinite(v) for v in values):
                raise RemoteError("the bridge needs a finite setpoint")
            target, velocity = dict(zip(AXES, values[:3])), dict(zip(AXES, values[3:]))
            self.sources.validate_fixed(target, velocity)
            speeds, timing = self._dispatch_parameters(target, velocity, remaining)
            signed = {}
            for i, a in enumerate(AXES):
                if a not in speeds:
                    continue
                if speeds[a] > self.axes[a]["max_speed"]:
                    raise RemoteError(f"{a} dispatched speed exceeds the node speed limit")
                if self.rail_config and speeds[a] > self.rail_config.velocity_m_s[i]:
                    raise RemoteError(f"{a} dispatched speed exceeds the configured rail speed limit")
                if self.rail_config:
                    delta = target[a] - self.latest_state["position"][a]
                    signed[a] = (0.0 if abs(delta) <= self.axes[a]["resolution"] / 4
                                 else math.copysign(speeds[a], delta))
                    maximum_change = self.rail_config.acceleration_m_s2[i] * self.period_s
                    if abs(signed[a] - self.last_velocity[a]) > maximum_change + 1e-12:
                        raise RemoteError(f"{a} dispatched speed change exceeds the configured rail acceleration limit")
            sent_target, sent_speed = {a: target[a] for a in self.real}, speeds
            status = "unconfirmed"
            ack = self.node.setpoint(sent_target, sent_speed, **timing) or {}
            status = "acknowledged"
            self.last_velocity.update(signed)
            now = time.monotonic()
            for a, axis in self.sim.items():
                axis.command(target[a], abs(velocity[a]), now)
            return f"ACK {int(self.stop_event.is_set())}"
        except Exception as error:
            detail = str(error)
            self._release()
            raise
        finally:
            self._record_command(step, status, detail, values, sent_target, sent_speed, ack)
