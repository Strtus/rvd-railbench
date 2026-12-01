import csv
import tempfile
import unittest
from pathlib import Path

from alignment_samples import read_encoders, read_optical


def optical(seq, time, **fields):
    return {
        "body": "Target", "frame": seq, "t_s": time, "source_elapsed_s": time,
        "age_s": 0.01, "world_x_m": 1.0, "world_y_m": 2.0, "world_z_m": 3.0,
        "valid": "true", **fields,
    }


def encoder(seq, time, **fields):
    return {"seq": seq, "t_s": time, "x_m": 1, "y_m": 2, "z_m": 3, "ok": 1, **fields}


class AlignmentSamplesTest(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "samples.csv"

    def write(self, rows):
        with self.path.open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
            writer.writeheader()
            writer.writerows(rows)

    def test_repeated_poll_and_stationary_target(self):
        self.write([
            optical(23, -0.1, body="Chaser", valid="false"),
            optical(23, -0.1), optical(23, -0.1, age_s=0.05),
            optical(26, 0.0, age_s=0.2), optical(34, 0.1),
        ])
        samples, counts = read_optical(self.path, 0.2)
        self.assertEqual(counts["rows"], 4)
        self.assertEqual(counts["rejected"], 1)
        self.assertEqual(counts["duplicate_seq"], 1)
        self.assertEqual(counts["repeated_snapshot"], 1)
        self.assertEqual(counts["invalid"], 0)
        self.assertEqual([s.seq for s in samples], [23, 26, 34])
        self.assertEqual([s.block_id for s in samples], [0, 0, 0])
        self.assertEqual(samples[0].xyz, (1.0, 2.0, 3.0))
        self.assertEqual(samples[0].source_t, -0.1)
        self.assertEqual(samples[1].age, 0.2)
        self.assertTrue(all(s.valid for s in samples))

    def test_invalid_stale_and_missing_samples_cut_once(self):
        self.write([
            optical(1, 0.0), optical(2, 0.01, valid="false"),
            optical(3, 0.02, age_s=0.21), optical(4, 0.03, age_s=-0.001),
            optical(5, 0.04, world_x_m="NaN", world_y_m="inf"),
            optical(6, 0.05, source_elapsed_s=""), optical(7, 0.06),
            optical(8, 0.07, world_z_m="unknown"), optical(9, 0.08),
        ])
        samples, counts = read_optical(self.path, 0.2)
        self.assertEqual([s.seq for s in samples], [1, 7, 9])
        self.assertEqual([s.block_id for s in samples], [0, 1, 2])
        self.assertEqual(counts["invalid"], 6)
        for key in ("flagged_invalid", "stale", "negative_age", "nonfinite", "missing", "malformed"):
            self.assertEqual(counts[key], 1)
        self.assertEqual(counts["blocks"], 3)

    def test_source_clock_repeat_and_regression(self):
        self.write([
            optical(1, 0.1), optical(2, 0.2, source_elapsed_s=0.1),
            optical(3, 0.21, source_elapsed_s=0.09), optical(4, 0.22),
        ])
        samples, counts = read_optical(self.path, 0.2)
        self.assertEqual([s.seq for s in samples], [1, 4])
        self.assertEqual([s.block_id for s in samples], [0, 1])
        self.assertEqual(counts["duplicate_source_time"], 1)
        self.assertEqual(counts["backward_source_time"], 1)
        self.assertEqual(counts["repeated_snapshot"], 0)

    def test_gaps_on_either_clock_split_without_dropping_endpoints(self):
        self.write([
            optical(1, 0.0), optical(2, 0.5, source_elapsed_s=0.05),
            optical(3, 0.55, source_elapsed_s=1.0), optical(4, 1.0, source_elapsed_s=1.5),
        ])
        samples, counts = read_optical(self.path, 0.1, max_gap_s=0.15)
        self.assertEqual([s.block_id for s in samples], [0, 1, 2, 3])
        self.assertEqual(counts["node_gaps"], 2)
        self.assertEqual(counts["source_gaps"], 2)
        self.assertEqual(counts["large_gaps"], 3)
        self.assertEqual(counts["rejected"], 0)

    def test_encoder_clock_sequence_and_late_invalid_sample(self):
        self.write([
            encoder(1, 0.0), encoder(2, 0.2), encoder(2, 0.2), encoder(3, 0.1, ok="false"),
            encoder(4, 0.3), encoder(5, 0.3, x_m=4), encoder(6, 0.4), encoder(2, 0.45),
            encoder(7, 0.5), encoder(8, 1.5),
        ])
        samples, counts = read_encoders(self.path)
        self.assertEqual([s.seq for s in samples], [1, 2, 4, 6, 7, 8])
        self.assertEqual([s.block_id for s in samples], [0, 1, 2, 3, 4, 5])
        self.assertIsNone(samples[0].source_t)
        self.assertIsNone(samples[0].age)
        self.assertEqual(counts["repeated_snapshot"], 1)
        self.assertEqual(counts["duplicate_time"], 2)
        self.assertEqual(counts["duplicate_seq"], 2)
        self.assertEqual(counts["backward_time"], 1)
        self.assertEqual(counts["backward_seq"], 1)
        self.assertEqual(counts["large_gaps"], 1)

    def test_shipped_files_keep_expected_observations(self):
        root = Path(__file__).resolve().parent / "data"
        for stage, n_optical, n_encoder in (("first", 1059, 143), ("continuation", 2483, 346)):
            with self.subTest(stage=stage):
                optical_samples, optical_counts = read_optical(root / stage / "mocap.csv", 0.2)
                encoder_samples, encoder_counts = read_encoders(root / stage / "encoders.csv")
                self.assertEqual(len(optical_samples), n_optical)
                self.assertEqual(len(encoder_samples), n_encoder)
                for counts in (optical_counts, encoder_counts):
                    self.assertEqual(counts["blocks"], 1)
                    self.assertEqual(counts["rejected"], 0)

    def test_columns_and_thresholds(self):
        self.write([encoder(1, 0.0)])
        with self.assertRaisesRegex(ValueError, "missing columns"):
            read_optical(self.path, 0.2)
        for value in (-0.1, float("nan"), float("inf")):
            with self.assertRaisesRegex(ValueError, "max_age_s"):
                read_optical(self.path, value)
        for value in (0.0, -0.1, float("nan"), float("inf")):
            with self.assertRaisesRegex(ValueError, "max_gap_s"):
                read_encoders(self.path, max_gap_s=value)


if __name__ == "__main__":
    unittest.main()
