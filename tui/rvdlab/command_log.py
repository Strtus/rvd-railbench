"""One audit row per controller command presented to a node bridge."""

import csv
from pathlib import Path
from typing import Any, Mapping

from .axis_sources import AXES


class CommandLog:
    def __init__(self, path: Path) -> None:
        self.stream = path.open("x", newline="", encoding="utf-8")
        try:
            self.writer = csv.writer(self.stream)
            self.writer.writerow(["step", "acknowledged", "status", "detail", "accepted_seq", "t_received", "t_applied"]
                                 + [f"{kind}_{a}" for kind in ("requested_target", "requested_velocity",
                                                                "sent_target", "sent_speed") for a in AXES])
            self.stream.flush()
        except Exception:
            self.stream.close()
            raise

    def write(self, step: int, status: str, detail: str, values: list[float],
              targets: Mapping[str, float], speeds: Mapping[str, float], ack: Mapping[str, Any]) -> None:
        self.writer.writerow([step, int(status == "acknowledged"), status, detail,
                              *(ack.get(key) for key in ("accepted_seq", "t_received", "t_applied")),
                              *values[:6], *(targets.get(a) for a in AXES), *(speeds.get(a) for a in AXES)])
        self.stream.flush()

    def close(self) -> None:
        self.stream.close()
