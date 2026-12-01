import asyncio
import csv
import json
import subprocess
import sys
import threading

import pytest
from textual.widgets import Button, Input, Select

from conftest import ROOT

pytest.importorskip("rvd_railnode")
from rvd_railnode.node import Node, Settings
from rvd_railnode.profile import SIMULATOR, load
from rvd_railnode.server import NodeServer, UserStore
from rvd_railnode.sim import SimBackend
from rvdlab.app import RvdLabApp
from rvdlab.project import find_build
from rvdlab.remote import REMOTE_TIMING, connect, move
from rvdlab.screens.node_view import ConfirmModal


EXAMPLES = ROOT / "examples" / "portability"


async def wait_for(pilot, condition):
    for _ in range(150):
        if condition():
            return
        await pilot.pause(0.1)
    raise AssertionError("timed out waiting for the simulated experiment")


@pytest.fixture
def subset_node(tmp_path, request):
    name = request.param
    if name == "xyz":
        profile = {"driver": "simulator", "poll_s": 0.05,
                   "axes": {a: dict(SIMULATOR["axes"][a], start=start)
                            for a, start in zip("xyz", (18.0, 0.03, -0.02))}}
    else:
        profile = load(EXAMPLES / f"{name}-node.json")
    backend = SimBackend(profile)
    rail = Node(backend, Settings.from_profile(profile))
    path = tmp_path / "users.json"
    path.write_text(json.dumps({"alice": "a" * 40}))
    server = NodeServer(("127.0.0.1", 0), rail, UserStore(path))
    rail.start()
    thread = threading.Thread(target=server.serve_forever, kwargs={"poll_interval": 0.05}, daemon=True)
    thread.start()
    connection = tmp_path / "connection.json"
    connection.write_text(json.dumps({"url": f"http://127.0.0.1:{server.server_port}", "token": "a" * 40}))
    try:
        yield name, connection, rail
    finally:
        server.shutdown()
        thread.join()
        rail.close()
        server.server_close()


@pytest.mark.parametrize("subset_node", ["x", "xy"], indirect=True)
@pytest.mark.skipif(find_build(ROOT).rail_main is None, reason="rail_main is not built")
async def test_partial_axis_templates_run_and_log_only_available_encoders(subset_node, tmp_path, monkeypatch):
    name, connection, rail = subset_node
    monkeypatch.setitem(REMOTE_TIMING, "clock_skew_s", 0.5)
    app = RvdLabApp(root=ROOT, configs=[EXAMPLES / f"{name}.ini"], experiments=tmp_path / "runs", node=connection)
    async with app.run_test(size=(140, 60)) as pilot:
        await pilot.press("3", "enter")
        page = app.screen
        page.query_one("#target", Select).value = "node"
        await pilot.pause()
        page.query_one("#start-x", Input).value = "17.995"
        page.query_one("#to-start", Button).press()
        await wait_for(pilot, lambda: isinstance(app.screen, ConfirmModal))
        assert "x=17.9950" in app.screen._text and "z=" not in app.screen._text
        assert ("y=" in app.screen._text) == ("y" in name)
        app.screen.query_one("#confirm-yes", Button).press()
        await wait_for(pilot, lambda: (rail.snapshot().get("job") or {}).get("status") == "completed")
        await wait_for(pilot, lambda: rail.snapshot()["control"] is None)
        assert rail.snapshot()["position"]["x"] == pytest.approx(17.995, abs=0.001)
        page.query_one("#max-steps", Input).value = "4"  # observe the response after the first moving target
        await pilot.press("f5")
        await wait_for(pilot, lambda: isinstance(app.screen, ConfirmModal))
        app.screen.query_one("#confirm-yes", Button).press()
        await wait_for(pilot, lambda: page.outcome is not None)
        assert page.outcome[0] == "LIMIT_REACHED", page.outcome
        assert rail.snapshot()["control"] is None
        with (page.experiment / "sensors.csv").open(newline="") as stream:
            rows = list(csv.DictReader(stream))
        assert rows
        for row in rows:
            assert all(bool(row[f"enc_{a}"]) == (a in name) for a in "xyz")
        report = json.loads(subprocess.check_output(
            [sys.executable, str(EXAMPLES / "score_approach.py"), str(page.experiment)], text=True))
        assert report["axes_scored"] == list(name) and report["node_backend"] == "simulator"
        assert report["acknowledged_commands"] == 4 and report["tracking_pairs"] == 3
        assert report["net_approach_m"] > 0 and report["distance_integral_m_s"] > 0


@pytest.mark.parametrize("subset_node", ["x"], indirect=True)
async def test_fixed_axis_rejects_preposition_before_any_lease(subset_node, tmp_path):
    _, connection, rail = subset_node
    config = tmp_path / "plane.ini"
    config.write_bytes((EXAMPLES / "x.ini").read_bytes())
    sources = json.loads((EXAMPLES / "x.axes.json").read_text())
    sources["axes"]["z"] = {"source": "fixed", "position_m": 0.0, "tolerance_m": 0.0001}
    config.with_suffix(".axes.json").write_text(json.dumps(sources))
    app = RvdLabApp(root=ROOT, configs=[config], experiments=tmp_path / "runs", node=connection)
    async with app.run_test(size=(140, 60)) as pilot:
        await pilot.press("3", "enter")
        page = app.screen
        page.query_one("#target", Select).value = "node"
        await pilot.pause()
        page.query_one("#to-start", Button).press()
        await wait_for(pilot, lambda: bool(page.message))
        assert "fixed" in page.message and app.screen is page
        assert rail.snapshot()["control"] is None and rail.backend.commands == 0


@pytest.mark.parametrize("subset_node", ["x"], indirect=True)
async def test_manual_move_targets_the_available_node_axis(subset_node, tmp_path):
    _, connection, rail = subset_node
    app = RvdLabApp(root=ROOT, configs=[EXAMPLES / "x.ini"], experiments=tmp_path / "runs", node=connection)
    async with app.run_test(size=(140, 70)) as pilot:
        await pilot.press("2", "enter")
        page = app.screen
        await wait_for(pilot, lambda: page.query_one("#by-y", Input).disabled)
        assert page.query_one("#by-z", Input).disabled
        page.query_one("#rail-x", Input).value = "17.995"
        page.query_one("#move-speed", Input).value = "0.01"
        page.query_one("#node-move-to", Button).press()
        await wait_for(pilot, lambda: isinstance(app.screen, ConfirmModal))
        assert "x:" in app.screen._text and "z:" not in app.screen._text
        app.screen.query_one("#confirm-yes", Button).press()
        await wait_for(pilot, lambda: (rail.snapshot().get("job") or {}).get("status") == "completed")
        assert rail.snapshot()["position"]["x"] == pytest.approx(17.995, abs=0.001)


@pytest.mark.parametrize("subset_node", ["xyz"], indirect=True)
@pytest.mark.skipif(find_build(ROOT).rail_main is None, reason="rail_main is not built")
async def test_legacy_simulated_z_keeps_the_start_seen_at_confirmation(subset_node, tmp_path, profiles, monkeypatch):
    _, connection, rail = subset_node
    monkeypatch.setitem(REMOTE_TIMING, "clock_skew_s", 0.5)
    app = RvdLabApp(root=ROOT, profiles=profiles, experiments=tmp_path / "runs", node=connection)
    async with app.run_test(size=(140, 60)) as pilot:
        await pilot.press("3", "enter")
        page = app.screen
        page.query_one("#target", Select).value = "node-xy"
        page.query_one("#max-steps", Input).value = "2"
        await pilot.press("f5")
        await wait_for(pilot, lambda: isinstance(app.screen, ConfirmModal))
        assert "-0.0200" in app.screen._text
        # A separate simulator client moves the unleased Z stage while the dialog is open.
        status = await asyncio.to_thread(move, connect(connection), {"z": -0.015}, 0.02, threading.Event())
        assert status == "completed"
        app.screen.query_one("#confirm-yes", Button).press()
        await wait_for(pilot, lambda: page.outcome is not None)
        assert page.outcome[0] == "LIMIT_REACHED", page.outcome
        note = json.loads((page.experiment / "rail_node.json").read_text())
        assert note["simulated_start"]["z"] == pytest.approx(-0.02)
        assert rail.snapshot()["position"]["z"] == pytest.approx(-0.015, abs=0.001)
