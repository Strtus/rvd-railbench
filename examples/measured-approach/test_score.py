"""Regression against the original 2026-11-21 two-segment optical scoring."""

import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from xml.etree import ElementTree

from score import nearest_distance_squared, path_blocks


class MeasuredApproachTests(unittest.TestCase):
    def test_archived_optical_results(self):
        script = Path(__file__).resolve().with_name("score.py")
        with tempfile.TemporaryDirectory() as run_dir:
            completed = subprocess.run(
                [sys.executable, "-B", str(script)], cwd=run_dir, capture_output=True, text=True, check=True,
            )
            summary = json.loads((Path(run_dir) / "summary.json").read_text(encoding="utf-8"))
            self.assertEqual(json.loads(completed.stdout), summary)
            self.assertEqual(ElementTree.parse(Path(run_dir) / "tracking.svg").getroot().tag,
                             "{http://www.w3.org/2000/svg}svg")
        self.assertFalse(summary["original_schedule_continuously_completed"])
        self.assertEqual([s["motion_frames"] for s in summary["segments"]], [970, 2278])
        self.assertEqual(summary["motion_frames"], 3248)
        self.assertEqual(summary["terminal_hold_frames"], 29)
        self.assertAlmostEqual(summary["interruption_s"], 181.3115821, places=6)
        for key, archived in [
            ("same_time_position_rms_mm", 108.92431999267025),
            ("original_path_distance_rms_mm", 6.728228778128427),
            ("settled_endpoint_error_mm", 5.19963208855525),
        ]:
            self.assertAlmostEqual(summary[key], archived, places=8)

    def test_distance_includes_height_and_projects_to_line_segments(self):
        path = [(float(x), 0.0, 0.0) for x in range(131)]
        path.append(path[-1])  # Repeated vertices can occur during a hold.
        self.assertEqual(nearest_distance_squared((64.5, 3.0, 4.0), path_blocks(path)), 25.0)
        self.assertEqual(nearest_distance_squared((135.0, 0.0, 0.0), path_blocks(path)), 25.0)


if __name__ == "__main__":
    unittest.main()
