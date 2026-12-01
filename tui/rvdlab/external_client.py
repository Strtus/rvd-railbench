"""Synchronous Python controller for an existing local RVDLAB external session."""

from __future__ import annotations

import ipaddress
import json
import math
import socket
from collections.abc import Callable
from dataclasses import dataclass
from itertools import count
from pathlib import Path

from .config import Vec3


@dataclass(frozen=True)
class Observation:
    """One measured Hill-frame position. Acquisition time is on the runtime's monotonic clock."""

    step: int
    acquired_s: float
    frame_id: int
    position_m: Vec3
    period_s: float


def _endpoint(ready_file: Path) -> tuple[str, int, float, str]:
    data = json.loads(Path(ready_file).read_text(encoding="utf-8"))
    if not isinstance(data, dict):
        raise ValueError("invalid RVDLAB ready file")
    host, port, period, token = (data.get(key) for key in ("host", "port", "period_s", "token"))
    try:
        address = ipaddress.ip_address(host)
    except ValueError:
        raise ValueError("ready file must specify a numeric loopback address") from None
    if not isinstance(host, str) or not address.is_loopback:
        raise ValueError("ready file must specify a numeric loopback address")
    if type(port) is not int or not 1 <= port <= 65535:
        raise ValueError("invalid port in ready file")
    if type(period) not in (float, int) or not math.isfinite(period) or period <= 0:
        raise ValueError("invalid control period in ready file")
    if not isinstance(token, str) or not token or not token.isascii() or not all('!' <= c <= '~' for c in token):
        raise ValueError("invalid authentication token in ready file")
    return str(address), port, float(period), token


def _reference_reply(step: int, reference: tuple[Vec3, Vec3]) -> bytes:
    try:
        target, velocity = reference
        if any(isinstance(vector, (str, bytes)) or len(vector) != 3 for vector in (target, velocity)):
            raise ValueError
        values = [float(v) for vector in (target, velocity) for v in vector]
        if not all(map(math.isfinite, values)):
            raise ValueError
    except (TypeError, ValueError, OverflowError):
        raise ValueError("controller must return two finite 3-vectors or None") from None
    return (f"REF {step} " + " ".join(format(value, ".17g") for value in values) + "\n").encode("ascii")


def run_controller(ready_file: Path, callback: Callable[[Observation], tuple[Vec3, Vec3] | None]) -> tuple[str, str]:
    """Connect after the launcher publishes ready_file and return the runtime's (outcome, reason).

    For each STATE, return the next Hill target in metres and signed velocity in m/s,
    or return None to request a normal stop. Exceptions from the callback close the
    connection and propagate to the caller. A missing END raises a connection error.
    """
    host, port, period, token = _endpoint(ready_file)
    with socket.create_connection((host, port), timeout=5) as peer, peer.makefile("rb") as incoming:
        peer.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        peer.settimeout(max(20.0, 3 * period))  # The gateway starts the runtime after HELLO.
        peer.sendall(f"HELLO {token}\n".encode("ascii"))
        last_time, last_frame = -math.inf, -1
        stopping = False
        for step in count():
            line = incoming.readline(4097)
            if not line:
                raise ConnectionError("external session closed before END")
            if len(line) > 4096 or not line.endswith(b"\n"):
                raise ValueError("invalid external protocol line")
            try:
                fields = line.decode("ascii").split()
            except UnicodeDecodeError:
                raise ValueError("external protocol requires ASCII") from None
            if len(fields) == 3 and fields[0] == "END" and fields[1] in {"COMPLETE", "STOPPED", "FAULT"}:
                return fields[1], fields[2]
            if stopping or len(fields) != 7 or fields[:2] != ["STATE", str(step)]:
                raise ValueError("expected the next STATE or a valid END")
            try:
                acquired, frame = float(fields[2]), int(fields[3])
                x, y, z = map(float, fields[4:])
            except ValueError:
                raise ValueError("invalid external STATE fields") from None
            if not all(map(math.isfinite, (acquired, x, y, z))) or acquired <= last_time or frame <= last_frame:
                raise ValueError("invalid or repeated external observation")
            last_time, last_frame = acquired, frame
            reference = callback(Observation(step, acquired, frame, (x, y, z), period))
            stopping = reference is None
            reply = f"STOP {step}\n".encode("ascii") if reference is None else _reference_reply(step, reference)
            peer.sendall(reply)
            peer.settimeout(max(3.0, 3 * period))
