"""Client for the rail-node protocol."""

from __future__ import annotations

import json
import select
import ssl
import threading
import urllib.error
import urllib.parse
import urllib.request
from http.client import HTTPConnection, HTTPException, HTTPSConnection
from pathlib import Path
from typing import Any, Iterable

from .node import PROTOCOL


class NodeError(RuntimeError):
    def __init__(self, message: str, status: int | None = None) -> None:
        super().__init__(message)
        self.status = status


def load_connection(path: str | Path) -> tuple[str, str, Path | None]:
    path = Path(path)
    try:
        data = json.loads(path.read_text(encoding="utf-8-sig"))
    except (OSError, ValueError) as exc:
        raise NodeError(f"cannot read {path}: {exc}") from None
    if not isinstance(data, dict) or not isinstance(data.get("url"), str) or not isinstance(data.get("token"), str):
        raise NodeError(f"{path} needs url and token")
    ca = data.get("ca_file")
    return data["url"], data["token"], (path.parent / ca if isinstance(ca, str) and ca else None)


class NodeClient:
    def __init__(self, url: str, token: str, ca_file: str | Path | None = None, timeout_s: float = 3.0) -> None:
        parts = urllib.parse.urlsplit(url)
        if (parts.scheme not in ("http", "https") or not parts.hostname or parts.username or parts.password
                or parts.path not in ("", "/") or parts.query or parts.fragment):
            raise NodeError(f"node URL must look like https://host:port, not {url!r}")
        if parts.scheme == "http" and parts.hostname not in ("127.0.0.1", "localhost", "::1"):
            raise NodeError("plain http is only allowed for a node on this computer")
        if not token.strip():
            raise NodeError("empty token")
        self.url = url.rstrip("/")
        self.token = token.strip()
        self.timeout_s = timeout_s
        self._context = None
        if parts.scheme == "https":
            self._context = ssl.create_default_context(cafile=str(ca_file) if ca_file else None)
        self._host, self._port = parts.hostname, parts.port
        self._via_proxy = (parts.hostname not in ("127.0.0.1", "localhost", "::1")
                           and bool(urllib.request.getproxies().get(parts.scheme))
                           and not urllib.request.proxy_bypass(parts.netloc))
        self._pool_lock = threading.Lock()
        self._idle: dict[bool, HTTPConnection] = {}
        self._pool_generation = 0
        self.lease: dict[str, Any] | None = None
        self.seq = 0
        self.heartbeat_error: Exception | None = None
        self._beat_stop = threading.Event()
        self._beat: threading.Thread | None = None

    @classmethod
    def from_connection(cls, path: str | Path, **kwargs: Any) -> NodeClient:
        url, token, ca = load_connection(path)
        return cls(url, token, ca, **kwargs)

    def request(self, method: str, path: str, body: dict[str, Any] | None = None,
                timeout: float | None = None) -> Any:
        headers = {"Authorization": f"Bearer {self.token}"}
        data = None
        if body is not None:
            data = json.dumps(body, allow_nan=False).encode()
            headers["Content-Type"] = "application/json"
        if not path.startswith("/") or path.startswith("//"):
            raise NodeError("node requests require a path on the configured origin")
        try:
            if self._via_proxy:
                # Preserve urllib's configured proxy, bypass and proxy-authentication behavior.
                request = urllib.request.Request(self.url + path, data=data, headers=headers, method=method)
                try:
                    with urllib.request.urlopen(request, timeout=timeout or self.timeout_s, context=self._context) as reply:
                        return json.load(reply)
                except urllib.error.HTTPError as exc:
                    with exc:
                        status, reason = exc.code, exc.reason
                        try:
                            raw = exc.read()
                        except (OSError, HTTPException):
                            raw = b""
            else:
                status, reason, raw = self._exchange(method, path, data, headers, timeout or self.timeout_s)
            if 200 <= status < 300:
                return json.loads(raw)
            try:
                message = json.loads(raw).get("error", reason)
            except (ValueError, AttributeError):
                message = reason
            raise NodeError(str(message), status)
        except (OSError, ValueError, HTTPException) as exc:
            raise NodeError(f"cannot reach the node at {self.url}: {exc}") from None

    def _exchange(self, method: str, path: str, data: bytes | None, headers: dict[str, str],
                  timeout: float) -> tuple[int, str, bytes]:
        heartbeat = path == "/v1/heartbeat"
        with self._pool_lock:
            connection = self._idle.pop(heartbeat, None)
            generation = self._pool_generation
        # An idle RPC socket has no outstanding responses. Discard a peer close before writing.
        if connection is not None and (connection.sock is None or select.select([connection.sock], [], [], 0)[0]):
            connection.close()
            connection = None
        retry_read = connection is not None and method == "GET"
        while True:
            if connection is None:
                if self._context is None:
                    connection = HTTPConnection(self._host, self._port, timeout=timeout)
                else:
                    connection = HTTPSConnection(self._host, self._port, timeout=timeout, context=self._context)
            try:
                if connection.sock is not None:
                    connection.sock.settimeout(timeout)
                connection.timeout = timeout
                connection.request(method, path, body=data, headers=headers)
                with connection.getresponse() as reply:
                    result = reply.status, reply.reason, reply.read()
                    reusable = not reply.will_close and connection.sock is not None
                if reusable:
                    with self._pool_lock:
                        if generation == self._pool_generation and heartbeat not in self._idle:
                            self._idle[heartbeat] = connection
                            connection = None
                return result
            except ConnectionError:
                # A server may retire a cached socket just after the idle check.
                # Only a read-only GET may be repeated, once and on a fresh connection.
                if not retry_read:
                    raise
                retry_read = False
            finally:
                if connection is not None:
                    connection.close()
                    connection = None

    def _close_connections(self) -> None:
        with self._pool_lock:
            self._pool_generation += 1
            idle, self._idle = self._idle, {}
        for connection in idle.values():
            connection.close()

    def capabilities(self) -> dict[str, Any]:
        result = self.request("GET", "/v1/capabilities")
        if result.get("protocol") != PROTOCOL:
            raise NodeError(f"node speaks {result.get('protocol')!r}, this client needs {PROTOCOL}")
        return result

    def state(self, fresh: bool = False) -> dict[str, Any]:
        if fresh:
            return self.request("GET", "/v1/state?fresh=1", timeout=10)
        return self.request("GET", "/v1/state")

    def clock(self) -> float:
        return float(self.request("GET", "/v1/clock")["server_time"])

    def acquire(self, mode: str, axes: Iterable[str], period_s: float = 1.0, timeout_s: float | None = None,
                heartbeat_s: float = 0.5) -> dict[str, Any]:
        if self.lease:
            raise NodeError("this client already holds control")
        body: dict[str, Any] = {"mode": mode, "axes": list(axes), "period_s": period_s}
        if timeout_s is not None:
            body["timeout_s"] = timeout_s
        self.lease = self.request("POST", "/v1/lease", body, timeout=30)
        self.seq, self.heartbeat_error = 0, None
        self._beat_stop = threading.Event()
        self._beat = threading.Thread(target=self._heartbeat, args=(heartbeat_s, self.lease, self._beat_stop), daemon=True,
                                      name="rail-node-heartbeat")
        self._beat.start()
        return self.lease

    def _heartbeat(self, interval: float, lease: dict[str, Any], stopped: threading.Event) -> None:
        while not stopped.wait(interval):
            try:
                self.request("POST", "/v1/heartbeat", {"lease_id": lease["lease_id"]})
            except NodeError as exc:
                if not stopped.is_set() and self.lease is lease:
                    self.heartbeat_error = exc
                return

    def _require_lease(self) -> dict[str, Any]:
        if self.lease is None:
            raise NodeError("this client holds no control lease")
        if self.heartbeat_error:
            raise NodeError(f"control heartbeat failed: {self.heartbeat_error}")
        return self.lease

    def setpoint(self, position: dict[str, float], speed: float | dict[str, float], *, deadline: float | None = None,
                 sample_time: float | None = None,
                 watchdog_deadline: float | None = None) -> dict[str, Any]:
        lease = self._require_lease()
        if deadline is None:
            deadline = self.clock() + lease["timeout_s"]
        self.seq += 1
        body = {"lease_id": lease["lease_id"], "instance_id": lease["instance_id"], "seq": self.seq,
                "deadline": deadline, "position": position, "speed": speed}
        if sample_time is not None:
            body["sample_time"] = sample_time
        if watchdog_deadline is not None:
            body["watchdog_deadline"] = watchdog_deadline
        try:
            receipt = self.request("POST", "/v1/setpoint", body, timeout=lease["timeout_s"] + 2.0)
            if (not isinstance(receipt, dict) or type(receipt.get("accepted_seq")) is not int
                    or receipt["accepted_seq"] != body["seq"]):
                raise NodeError("node returned no matching setpoint acknowledgement")
            return receipt
        except NodeError as exc:
            if exc.status is not None and 400 <= exc.status < 500:
                raise
            # The write may already have reached some or all drives. Never re-send it.
            if self.lease is lease:
                self._end_lease()
            try:
                self.request("POST", "/v1/release", {"lease_id": lease["lease_id"]}, timeout=self.timeout_s)
            except NodeError:
                pass  # If release is unreachable, the independent node watchdog still expires.
            finally:
                self._close_connections()
            raise

    def task(self, points: list[dict[str, Any]]) -> dict[str, Any]:
        lease = self._require_lease()
        return self.request("POST", "/v1/task", {"lease_id": lease["lease_id"], "points": points})

    def stop(self) -> dict[str, Any]:
        try:
            return self.request("POST", "/v1/stop", {}, timeout=30)
        finally:
            self._end_lease()
            self._close_connections()

    def reset(self) -> dict[str, Any]:
        return self.request("POST", "/v1/reset", {}, timeout=30)

    def park(self) -> dict[str, Any]:
        return self.request("POST", "/v1/park", {}, timeout=30)

    def release(self) -> None:
        lease = self.lease
        if lease is None:
            self._close_connections()
            return
        self._end_lease()
        try:
            self.request("POST", "/v1/release", {"lease_id": lease["lease_id"]}, timeout=30)
        except NodeError as exc:
            if exc.status != 409:  # 409: the node already revoked control
                raise
        finally:
            self._close_connections()

    def _end_lease(self) -> None:
        self._beat_stop.set()
        beat, self._beat = self._beat, None
        if beat and beat is not threading.current_thread():
            beat.join(timeout=5)
        self.lease = None

    def close(self) -> None:
        self.release()

    def __enter__(self) -> NodeClient:
        return self

    def __exit__(self, *_: Any) -> None:
        self.close()
