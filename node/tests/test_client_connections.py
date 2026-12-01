"""Observe client sockets at the loopback peer, independently of the client implementation."""

import json
import socket
import ssl
import threading
import urllib.request
from contextlib import contextmanager
from io import BytesIO

import pytest
from conftest import wait_for

from rvd_railnode.client import NodeClient, NodeError
from rvd_railnode.server import Handler, NodeServer, UserStore, tls_context


TOKEN = "local-test-token" * 3


@pytest.fixture
def local_node(tmp_path, make_node):
    @contextmanager
    def serve(protocol="HTTP/1.1", *, tls=False, wait_for_heartbeat=False, drop_setpoint=None):
        opened, closed = [], []
        blocked = threading.Event()
        renewed = threading.Event()

        class ObservedHandler(Handler):
            protocol_version = protocol

            def setup(self):
                super().setup()
                opened.append(self.client_address)

            def finish(self):
                try:
                    super().finish()
                finally:
                    closed.append(self.client_address)

            def do_GET(self):
                if wait_for_heartbeat and self.path == "/v1/state?fresh=1":
                    blocked.set()
                    if not renewed.wait(3):
                        self._reply(503, {"error": "heartbeat did not reach the server during state read"})
                        return
                super().do_GET()

            def do_POST(self):
                super().do_POST()
                if self.path == "/v1/heartbeat" and blocked.is_set():
                    renewed.set()

            def _reply(self, status, value):
                if drop_setpoint is not None and self.path == "/v1/setpoint":
                    drop_setpoint.append(status)
                    if len(drop_setpoint) == 1:
                        self.close_connection = True
                        self.connection.shutdown(socket.SHUT_RDWR)
                        return
                super()._reply(status, value)

        users = tmp_path / "users.json"
        users.write_text(json.dumps({"lab": TOKEN}), encoding="utf-8")
        ca, context = None, None
        if tls:
            pytest.importorskip("cryptography")
            from rvd_railnode.cli import _identity

            ca_pem, _, cert, key, _ = _identity("rail.test.invalid")
            ca = tmp_path / "ca.pem"
            ca.write_bytes(ca_pem)
            (tmp_path / "cert.pem").write_bytes(cert)
            (tmp_path / "key.pem").write_bytes(key)
            context = tls_context(tmp_path / "cert.pem", tmp_path / "key.pem")

        node = make_node(lease_ttl_s=4.0)
        with NodeServer(("127.0.0.1", 0), node, UserStore(users), tls=context) as server:
            server.RequestHandlerClass = ObservedHandler
            thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.02}, daemon=True)
            thread.start()
            url = f"{'https' if tls else 'http'}://127.0.0.1:{server.server_port}"
            try:
                yield url, ca, opened, closed
            finally:
                renewed.set()
                server.shutdown()
                thread.join(timeout=3)

    return serve


@pytest.mark.parametrize(("protocol", "connections"), [("HTTP/1.1", 1), ("HTTP/1.0", 4)])
def test_successive_reads_reuse_only_persistent_connections(local_node, protocol, connections):
    with local_node(protocol) as (url, _, opened, closed):
        with NodeClient(url, TOKEN) as client:
            for _ in range(2):
                assert client.state()["backend"] == "simulator"
                assert client.clock() > 0
            assert len(opened) == connections
        wait_for(lambda: len(closed) == connections, timeout=2)


def test_error_response_does_not_contaminate_the_next_read(local_node):
    with local_node() as (url, _, opened, closed):
        with NodeClient(url, TOKEN) as client:
            client.clock()
            with pytest.raises(NodeError, match="unknown endpoint") as rejected:
                client.request("GET", "/v1/not-a-node-endpoint")
            assert rejected.value.status == 404
            assert client.state()["backend"] == "simulator"
        wait_for(lambda: len(opened) == len(closed), timeout=2)


def test_lease_renews_during_a_foreground_read(local_node):
    with local_node(wait_for_heartbeat=True) as (url, _, opened, closed):
        with NodeClient(url, TOKEN) as client:
            client.acquire("task", ["x"], period_s=0.1, heartbeat_s=0.05)
            assert client.state(fresh=True)["control"]["owner"] == "lab"
            assert len(opened) == 2
        wait_for(lambda: len(closed) == len(opened), timeout=2)


def test_lost_reply_does_not_send_a_second_setpoint(local_node):
    responses = []
    with local_node(drop_setpoint=responses) as (url, _, _, _):
        with NodeClient(url, TOKEN) as client:
            client.acquire("stream", ["x"], period_s=0.1, timeout_s=0.8)
            with pytest.raises(NodeError) as uncertain:
                client.setpoint({"x": 0.0}, 0.2)
            assert uncertain.value.status is None and client.lease is None
        assert responses == [200]


def test_https_reuses_the_verified_peer_and_checks_the_hostname(local_node, monkeypatch):
    with local_node(tls=True) as (url, ca, opened, closed):
        with NodeClient(url, TOKEN, ca) as client:
            client.clock()
            assert client.state()["backend"] == "simulator"
            assert len(opened) == 1
        wait_for(lambda: len(closed) == 1, timeout=2)

        # Resolve the intentionally different certificate name only to our test server.
        getaddrinfo = socket.getaddrinfo

        def resolve_local_name(host, *args, **kwargs):
            assert host == "other-rail.invalid"
            return getaddrinfo("127.0.0.1", *args, **kwargs)

        monkeypatch.setattr(socket, "getaddrinfo", resolve_local_name)
        monkeypatch.setattr(urllib.request, "getproxies", lambda: {})
        with NodeClient(url.replace("127.0.0.1", "other-rail.invalid"), TOKEN, ca) as client:
            with pytest.raises(NodeError, match="(?i)certificate.verify.failed|hostname mismatch"):
                client.clock()


def test_remote_https_preserves_configured_proxy_and_tls_verification(monkeypatch):
    monkeypatch.setattr(urllib.request, "getproxies", lambda: {"https": "http://127.0.0.1:12345"})
    monkeypatch.setattr(urllib.request, "proxy_bypass", lambda host: False)
    requests = []

    def proxied_request(request, *, timeout, context):
        assert request.full_url == "https://rail.test.invalid:8100/v1/clock"
        assert request.get_method() == "GET" and request.get_header("Authorization") == f"Bearer {TOKEN}"
        assert timeout > 0 and context.verify_mode == ssl.CERT_REQUIRED and context.check_hostname
        requests.append(request.full_url)
        return BytesIO(b'{"server_time": 4.5}')

    monkeypatch.setattr(urllib.request, "urlopen", proxied_request)
    # A direct socket would violate the selected proxy route. Fail before doing any DNS lookup.
    monkeypatch.setattr(socket, "getaddrinfo", lambda *args, **kwargs: pytest.fail("unexpected direct lookup"))
    with NodeClient("https://rail.test.invalid:8100", TOKEN) as client:
        assert client.clock() == 4.5
    assert len(requests) == 1


@pytest.mark.parametrize("host", ["127.0.0.1", "rail.test.invalid"])
def test_loopback_and_bypassed_https_use_direct_persistent_connections(local_node, monkeypatch, host):
    with local_node(tls=True) as (url, ca, opened, _):
        monkeypatch.setattr(urllib.request, "getproxies", lambda: {"https": "http://127.0.0.1:12345"})
        monkeypatch.setattr(urllib.request, "proxy_bypass", lambda hostname: hostname.split(":")[0] == "rail.test.invalid")
        monkeypatch.setattr(urllib.request, "urlopen", lambda *a, **kw: pytest.fail("unexpected proxy route"))
        getaddrinfo = socket.getaddrinfo

        def resolve(hostname, *args, **kwargs):
            assert hostname == host
            return getaddrinfo("127.0.0.1", *args, **kwargs)

        monkeypatch.setattr(socket, "getaddrinfo", resolve)
        with NodeClient(url.replace("127.0.0.1", host), TOKEN, ca) as client:
            client.clock()
            client.state()
            assert len(opened) == 1
