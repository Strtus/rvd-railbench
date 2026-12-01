"""Offline encoder/optical alignment regression, including support and frame conventions."""

import csv
import json
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path

from align_sensors import HERE, bracket, compare, to_rail
from alignment_samples import Sample


class AlignmentTests(unittest.TestCase):
    def test_published_data_via_cli(self):
        with tempfile.TemporaryDirectory() as directory:
            output = Path(directory) / "result"
            proc = subprocess.run([sys.executable, "-B", str(HERE / "align_sensors.py"), "--output", str(output)],
                                  cwd=directory, text=True, capture_output=True, check=True)
            summary = json.loads((output / "sensor-alignment.json").read_text(encoding="utf-8"))
            self.assertEqual(json.loads(proc.stdout), summary)
            with (output / "aligned-samples.csv").open(encoding="utf-8", newline="") as stream:
                pairs = list(csv.DictReader(stream))
        self.assertEqual([s["paired"] for s in summary["segments"]], [129, 319])
        for s, residual, drift in zip(summary["segments"], [0.730481, 8.535233], [-0.795420, -11.283506]):
            self.assertAlmostEqual(s["residual"]["rms_3d_mm"], residual, places=5)
            self.assertAlmostEqual(s["elapsed_node_minus_elapsed_camera_ms"]["median"], drift, places=5)
        self.assertEqual(len(pairs), 448)
        self.assertTrue(all(0.0 <= float(p["fraction"]) <= 1.0 for p in pairs))
        self.assertAlmostEqual(summary["combined_residual"]["rms_3d_mm"], 7.212967545, places=7)
        self.assertAlmostEqual(summary["combined_residual"]["mean_xyz_mm"][0], 5.09181556, places=7)
        self.assertAlmostEqual(summary["same_time_reference_rms_mm"]["optical"], 109.56952334, places=6)
        self.assertAlmostEqual(summary["same_time_reference_rms_mm"]["encoder"], 113.39369762, places=6)

    def test_no_extrapolation_or_interpolation_across_block_boundaries(self):
        def sample(t, block_id):
            return Sample(int(t), t, (0, 0, 0), t, 0, True, block_id)

        samples = [sample(1, 0), sample(2, 1), sample(3, 1)]
        times = [p.t for p in samples]
        self.assertEqual(bracket(samples, times, 0)[1], "outside_optical_support")
        self.assertEqual(bracket(samples, times, 4)[1], "outside_optical_support")
        self.assertEqual(bracket(samples, times, 1.5)[1], "optical_gap_or_invalid_barrier")
        self.assertEqual(bracket(samples, times, 2), ((samples[1], samples[1]), None))
        self.assertEqual(bracket(samples, times, 2.5), ((samples[1], samples[2]), None))

    def test_tighter_gap_can_report_no_pairs_without_fabricating_an_error(self):
        summary, pairs = compare(HERE / "data", max_gap_s=0.005)
        self.assertEqual(pairs, [])
        self.assertIsNone(summary["combined_residual"])
        for s in summary["segments"]:
            self.assertEqual(s["motion_encoder_samples"], sum(s["excluded"].values()))
            self.assertGreater(s["optical_input_quality"]["large_gaps"], 0)

    def test_calibration_applies_scale_rotation_translation_origin_and_units(self):
        transform = [[0, 2, 0], [-3, 0, 0], [0, 0, 1]]
        basis = [[1, 0, 0], [0, 0, 1], [0, -1, 0]]
        # A one-metre displacement must become 2000 mm on the output Z axis.
        self.assertEqual(to_rail([3, 4, 5], [2, 4, 5], transform, basis), (0, 0, 2000))


if __name__ == "__main__":
    unittest.main()
