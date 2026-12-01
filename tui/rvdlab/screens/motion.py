from __future__ import annotations

import threading
from typing import Any

from rich.console import Group
from rich.text import Text
from textual import on, work
from textual.app import ComposeResult
from textual.binding import Binding
from textual.containers import Horizontal, VerticalScroll
from textual.widgets import Button, Footer, Input, Static

from ..config import Vec3, envelope_violations, hill_to_rail, rail_to_hill
from ..remote import AXES, connect, held_axes, level, move, park
from .base import DIM, Page, heading
from .node_view import ConfirmModal, node_view
from .overview import axis_table, mapping_table

NUMBER = r"[-+0-9.eE]*"


class MotionScreen(Page):
    TITLE_TEXT = "Motion Control"
    BINDINGS = [*Page.BINDINGS, Binding("f9", "node_stop", "Stop rail")]

    def compose(self) -> ComposeResult:
        yield from self.compose_title()
        with VerticalScroll(classes="body"):
            yield Static(id="motion-notice", classes="notice")
            yield Static(id="motion-tables")
            yield Static(heading("Frame conversion"), classes="section-title")
            for side in ("hill", "rail"):
                with Horizontal(classes="vec-row"):
                    yield Static("Hill [m]" if side == "hill" else "Rail [m]", classes="vec-label")
                    for axis in "xyz":
                        yield Input(id=f"{side}-{axis}", classes="vec-input", compact=True,
                                    placeholder=axis, restrict=r"[-+0-9.eE]*")
            yield Static(id="envelope", classes="envelope")
            with Horizontal(classes="button-row"):
                yield Button("Use as simulation start", id="use-start", compact=True)
            yield Static(heading("Rail node"), classes="section-title")
            yield Static(id="node-view")
            with Horizontal(classes="vec-row"):
                yield Static("Move by [m]", classes="vec-label")
                for axis in AXES:
                    yield Input(id=f"by-{axis}", classes="vec-input", compact=True, placeholder=axis, restrict=NUMBER)
            with Horizontal(classes="vec-row"):
                yield Static("Speed [m/s]", classes="vec-label")
                yield Input(id="move-speed", classes="vec-input", compact=True, placeholder="0.002", restrict=NUMBER)
            with Horizontal(classes="button-row"):
                yield Button("Move by", id="node-move-by", compact=True)
                yield Button("Move to Rail [m]", id="node-move-to", compact=True)
                yield Button("Stop rail  F9", id="node-stop", compact=True)
            with Horizontal(classes="button-row"):
                yield Button("Level platform", id="node-level", compact=True)
                yield Button("Park platform", id="node-park", compact=True)
                yield Button("Reset fault", id="node-reset", compact=True)
            yield Static(id="node-message", classes="context")
        yield Footer()

    def on_mount(self) -> None:
        self.synced_with: tuple = ()
        self.node_path = self.lab.node_path
        self.node: Any = None
        self.capabilities: dict[str, Any] | None = None
        self.state: dict[str, Any] | None = None
        self.cancel: threading.Event | None = None
        self.visible = False
        if self.node_path is None:
            self.query_one("#node-view", Static).update(Text(
                "No rail node connection. Put the access folder from the node administrator in ~/.rvdlab/node/ "
                "or start rvdlab --node PATH/connection.json.", style=DIM))
        else:
            try:
                self.node = connect(self.node_path)
            except Exception as error:
                self.query_one("#node-view", Static).update(Text(f"{self.node_path}: {error}", style="bold"))
            self.set_interval(0.5, self.poll_node)

    def on_screen_suspend(self) -> None:
        self.visible = False

    def on_screen_resume(self) -> None:
        self.visible = True
        p = self.project
        stamp = (p.rail_profile, tuple(p.profile.files))
        if stamp != self.synced_with:
            self.synced_with = stamp
            self.show_hill(p.profile.simulation.start_hill_m)
        notice = ("Motion commands use the connected rail node and its available axes." if self.node_path
                  else "Frame conversion is available. Connect a rail node to issue motion commands.")
        source = (f"rail profile {p.rail_profile}" if p.rail_profile else
                  "the selected configuration" if p.explicit_configs else "the example configuration")
        notice += f"\nLimits and mapping below come from {source}; change them in [6] Rail Setup."
        self.query_one("#motion-notice", Static).update(Text(notice, style=DIM))
        self.query_one("#motion-tables", Static).update(Group(
            heading("Rail envelope"), axis_table(p.profile.rail), Text(""),
            heading("Hill to rail mapping"), mapping_table(p.profile.rail), Text("")))

    def read(self, side: str) -> Vec3 | None:
        try:
            x, y, z = (float(self.query_one(f"#{side}-{a}", Input).value) for a in "xyz")
        except ValueError:
            return None
        return (x, y, z)

    def write(self, side: str, vec: Vec3) -> None:
        for axis, value in zip("xyz", vec):
            self.query_one(f"#{side}-{axis}", Input).value = f"{value:.6g}"

    def show_hill(self, hill: Vec3) -> None:
        self.write("hill", hill)
        rail = hill_to_rail(self.project.profile.rail, hill)
        self.write("rail", rail)
        self.check(rail)

    def check(self, rail: Vec3 | None) -> None:
        if rail is None:
            message = Text("enter three numbers", style=DIM)
        else:
            violations = envelope_violations(self.project.profile.rail, rail)
            message = Text("outside envelope: " + "; ".join(violations), style="bold") if violations \
                else Text("inside rail envelope", style=DIM)
        self.query_one("#envelope", Static).update(message)

    @on(Input.Changed, ".vec-input")
    def changed(self, event: Input.Changed) -> None:
        if not event.input.has_focus:  # programmatic update of the other row
            return
        side = (event.input.id or "").split("-")[0]
        if side not in ("hill", "rail"):
            return
        vec = self.read(side)
        if vec is None:
            self.check(None)
            return
        rail_config = self.project.profile.rail
        if side == "hill":
            rail = hill_to_rail(rail_config, vec)
            self.write("rail", rail)
        else:
            rail = vec
            self.write("hill", rail_to_hill(rail_config, vec))
        self.check(rail)

    @on(Button.Pressed, "#use-start")
    def use_start(self) -> None:
        hill = self.read("hill")
        if hill is None:
            self.notify("Hill position is incomplete", severity="warning")
            return
        self.lab.start_override = hill
        self.notify(f"Simulation start set to ({hill[0]:g}, {hill[1]:g}, {hill[2]:g}) m")

    # rail node

    @work(thread=True, exclusive=True, group="node-poll")
    def poll_node(self) -> None:
        if self.node is None or not self.visible:
            return
        try:
            capabilities = self.capabilities or self.node.capabilities()
            state = self.node.state()
        except Exception as error:
            self.capabilities = None
            self.app.call_from_thread(self.show_node, None, str(error))
            return
        self.capabilities, self.state = capabilities, state
        self.app.call_from_thread(self.show_node, state, None)

    def show_node(self, state: dict[str, Any] | None, error: str | None) -> None:
        view = self.query_one("#node-view", Static)
        available = self.movable_axes() if state is not None else ()
        for axis in AXES:
            self.query_one(f"#by-{axis}", Input).disabled = axis not in available
        if state is None or self.capabilities is None:
            view.update(Text(f"{self.node_path}: {error}", style="bold"))
        else:
            view.update(node_view(state, self.capabilities))

    def say(self, message: str) -> None:
        self.query_one("#node-message", Static).update(Text(message, style=DIM))

    def movable_axes(self) -> tuple[str, ...]:
        axes = (self.capabilities or {}).get("axes", {})
        return tuple(a for a in AXES if a in axes and axes[a]["motion"])

    def speed(self) -> float | None:
        try:
            value = float(self.query_one("#move-speed", Input).value)
        except ValueError:
            return None
        return value if value > 0 else None

    def request_move(self, goal: dict[str, float], what: str) -> None:
        if self.node is None or self.state is None or self.capabilities is None:
            self.notify("The rail node is not connected", severity="warning")
            return
        speed = self.speed()
        if speed is None:
            self.notify("Enter a positive speed", severity="warning")
            return
        if not goal or any(a not in self.movable_axes() for a in goal):
            self.notify("Select a movable node axis", severity="warning")
            return
        rail = self.project.profile.rail
        positions = self.state["position"] | goal
        outside = [a for i, a in enumerate(AXES) if a in positions
                   and (positions[a] is None or not rail.minimum_m[i] <= positions[a] <= rail.maximum_m[i])]
        if outside:
            self.notify(f"outside the rail envelope or missing feedback: {', '.join(outside)}", severity="error")
            return
        if any(self.state["position"].get(a) is None for a in goal):
            self.notify("No position feedback for the selected axis", severity="error")
            return
        lines = [f"{a}: {self.state['position'].get(a):.6f} -> {v:.6f} m" for a, v in goal.items()]
        text = (f"{what} at {speed:g} m/s on the real rail.\n" + "\n".join(lines)
                + "\n\nWatch the rail and keep the emergency stop within reach. F9 stops it.")
        self.app.push_screen(ConfirmModal("Move the rail", text, "Move"),
                             lambda ok: self.run_move(goal, speed) if ok else None)

    @on(Button.Pressed, "#node-move-by")
    def move_by(self) -> None:
        if self.state is None:
            self.notify("The rail node is not connected", severity="warning")
            return
        goal = {}
        for axis in self.movable_axes():
            text = self.query_one(f"#by-{axis}", Input).value.strip()
            if text:
                try:
                    delta = float(text)
                except ValueError:
                    self.notify(f"{axis}: not a number", severity="warning")
                    return
                if delta:
                    position = self.state["position"].get(axis)
                    if position is None:
                        self.notify(f"No position feedback for {axis}", severity="error")
                        return
                    goal[axis] = position + delta
        if not goal:
            self.notify("Enter an offset for at least one axis", severity="warning")
            return
        self.request_move(goal, "Move by the given offsets")

    @on(Button.Pressed, "#node-move-to")
    def move_to(self) -> None:
        rail = self.read("rail")
        if rail is None:
            self.notify("Rail position is incomplete", severity="warning")
            return
        movable = self.movable_axes()
        self.request_move({a: v for a, v in zip(AXES, rail) if a in movable}, "Move to the Rail [m] position")

    @work(thread=True, exclusive=True, group="node-move")
    def run_move(self, goal: dict[str, float], speed: float) -> None:
        self.cancel = threading.Event()
        self.app.call_from_thread(self.say, "moving ...")
        try:
            status = move(connect(self.node_path), goal, speed, self.cancel)  # type: ignore[arg-type]
        except Exception as error:
            status = f"failed: {error}"
        self.app.call_from_thread(self.say, f"move {status}")

    def held(self) -> dict[str, Any] | None:
        if self.node is None or self.state is None or self.capabilities is None:
            self.notify("The rail node is not connected", severity="warning")
            return None
        axes = held_axes(self.capabilities)
        if not axes:
            self.notify("This node has no held axes", severity="warning")
        return axes or None

    @on(Button.Pressed, "#node-level")
    def level_platform(self) -> None:
        axes = self.held()
        if axes is None:
            return
        lines = [f"{n}: {self.state['position'].get(n):.4f} -> 0 rad at "
                 f"{a.get('park_speed') or 0.2 * a['max_speed']:g} rad/s" for n, a in axes.items()]
        text = ("Level the platform on the real rail.\n" + "\n".join(lines)
                + "\n\nThe node keeps holding it there. F9 stops it.")
        self.app.push_screen(ConfirmModal("Level the platform", text, "Level"),
                             lambda ok: self.run_held(level, "level") if ok else None)

    @on(Button.Pressed, "#node-park")
    def park_platform(self) -> None:
        axes = self.held()
        if axes is None:
            return
        lines = [f"{n}: {self.state['position'].get(n):.4f} -> {a['park']:g} rad" for n, a in axes.items()
                 if a.get("park") is not None]
        text = ("Park the platform: it moves slowly to its rest position and is then released.\n"
                + "\n".join(lines) + "\n\nRelease it only where it can rest unpowered. F9 stops it.")
        self.app.push_screen(ConfirmModal("Park the platform", text, "Park"),
                             lambda ok: self.run_held(park, "park") if ok else None)

    @work(thread=True, exclusive=True, group="node-move")
    def run_held(self, action: Any, name: str) -> None:
        self.cancel = threading.Event()
        self.app.call_from_thread(self.say, f"{name} ...")
        try:
            status = action(connect(self.node_path), self.cancel)  # type: ignore[arg-type]
        except Exception as error:
            status = f"failed: {error}"
        self.app.call_from_thread(self.say, f"{name} {status}")

    @on(Button.Pressed, "#node-reset")
    def reset_fault(self) -> None:
        if self.node is None or self.state is None:
            self.notify("The rail node is not connected", severity="warning")
            return
        if not self.state.get("fault"):
            self.say("no fault to reset")
            return
        text = (f"Clear the fault:\n{self.state['fault']}\n\n"
                "Do this only once its cause is fixed. Clearing it moves nothing.")
        self.app.push_screen(ConfirmModal("Reset the fault", text, "Reset"),
                             lambda ok: self.run_reset() if ok else None)

    @work(thread=True, group="node-stop")
    def run_reset(self) -> None:
        try:
            state = connect(self.node_path).reset()  # type: ignore[arg-type]
            message = f"reset · {state['state']}" + (f" · fault {state['fault']}" if state["fault"] else "")
        except Exception as error:
            message = f"reset failed: {error}"
        self.app.call_from_thread(self.say, message)

    @on(Button.Pressed, "#node-stop")
    def action_node_stop(self) -> None:
        if self.cancel is not None:
            self.cancel.set()
        if self.node_path is not None:
            self.stop_node()

    @work(thread=True, group="node-stop")
    def stop_node(self) -> None:
        try:
            state = connect(self.node_path).stop()  # type: ignore[arg-type]
            message = f"stopped · {state['state']}" + (f" · fault {state['fault']}" if state["fault"] else "")
        except Exception as error:
            message = f"STOP FAILED: {error}. Use the emergency stop."
        self.app.call_from_thread(self.say, message)
