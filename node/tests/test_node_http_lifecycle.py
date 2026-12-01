import http.client
import json
import socket
import ssl
import threading
import time
from contextlib import ExitStack, closing, contextmanager

import pytest

from rvd_railnode.server import NodeServer, UserStore, tls_context


TOKEN = "local-node-test-token-" * 2
HEADERS = {"Authorization": "Bearer " + TOKEN}


@contextmanager
def running_server(tmp_path, node, tls=None):
    users = tmp_path / "users.json"
    users.write_text(json.dumps({"observer": TOKEN}))
    with NodeServer(("127.0.0.1", 0), node, UserStore(users), tls=tls, io_timeout_s=30) as server:
        thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.01})
        thread.start()
        try:
            yield server
        finally:
            server.shutdown()
            thread.join()


@pytest.mark.parametrize("tls", [False, True], ids=["http", "https"])
def test_reuses_one_connection_and_server_close_ends_the_idle_session(tmp_path, make_node, tls):
    server_context = client_context = None
    if tls:
        pytest.importorskip("cryptography")
        from rvd_railnode.cli import _identity

        ca, _, certificate, key, _ = _identity("127.0.0.1")
        for name, content in [("ca", ca), ("cert", certificate), ("key", key)]:
            (tmp_path / (name + ".pem")).write_bytes(content)
        server_context = tls_context(tmp_path / "cert.pem", tmp_path / "key.pem")
        client_context = ssl.create_default_context(cafile=str(tmp_path / "ca.pem"))
    with ExitStack() as cleanup:
        with running_server(tmp_path, make_node(allow_motion=False), server_context) as server:
            if tls:
                client = http.client.HTTPSConnection("127.0.0.1", server.server_port, context=client_context, timeout=3)
            else:
                client = http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=3)
            cleanup.callback(client.close)
            for path in ("/v1/capabilities", "/v1/state", "/v1/clock"):
                client.request("GET", path, headers=HEADERS)
                with client.getresponse() as reply:
                    assert reply.status == 200 and reply.version == 11 and not reply.will_close
                    assert json.loads(reply.read())
            assert server.tcp_connections_accepted == 1
            closing_started = time.monotonic()
        assert time.monotonic() - closing_started < 3.0
        assert client.sock is not None and client.sock.recv(1) == b""


def test_explicit_close_and_http_10_clients(tmp_path, make_node):
    with running_server(tmp_path, make_node(allow_motion=False)) as server:
        with closing(http.client.HTTPConnection("127.0.0.1", server.server_port, timeout=3)) as client:
            client.request("GET", "/v1/clock", headers={**HEADERS, "Connection": "close"})
            with client.getresponse() as reply:
                assert reply.will_close and "server_time" in json.loads(reply.read())
            assert client.sock is None
        with socket.create_connection(("127.0.0.1", server.server_port), timeout=3) as legacy:
            legacy.sendall(f"GET /v1/clock HTTP/1.0\r\nAuthorization: Bearer {TOKEN}\r\n\r\n".encode())
            with http.client.HTTPResponse(legacy) as reply:
                reply.begin()
                assert reply.status == 200 and reply.will_close and "server_time" in json.loads(reply.read())
            assert legacy.recv(1) == b""
        assert server.tcp_connections_accepted == 2
