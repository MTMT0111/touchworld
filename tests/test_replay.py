"""Regression cases for the synthetic session tool, including its CLI exit status."""
from contextlib import redirect_stderr, redirect_stdout
from io import StringIO
import json
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

from tools import benchmark_and_replay as replay


class ReplayTests(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.path = Path(tmp.name) / "session.jsonl"
        replay.record_scenario_session(self.path, "glass", 4)
        self.rows = [json.loads(s) for s in self.path.read_text(encoding="utf-8").splitlines()]

    def write_rows(self, rows):
        self.path.write_text("".join(json.dumps(row) + "\n" for row in rows), encoding="utf-8")

    def check_cli_failure(self, status, *args):
        stdout, stderr = StringIO(), StringIO()
        with patch("sys.argv", ["touchworld-benchmark", *args]):
            with redirect_stdout(stdout), redirect_stderr(stderr), self.assertRaises(SystemExit) as error:
                replay.main()
        self.assertEqual(error.exception.code, status, stderr.getvalue())
        return stdout.getvalue(), stderr.getvalue()

    def test_pulse_edges_and_hand_sweep(self):
        # Independent reference for the first on/off cycle in the glass fixture.
        self.assertEqual(self.rows[0]["expected_mode"], "CRUISE")
        self.assertEqual(self.rows[0]["expected_tremor_mask"], 6)
        self.assertEqual(self.rows[0]["expected_rtp_9"], [0, 64, 64, 0, 0, 0, 0, 64, 64])
        self.assertEqual(self.rows[3]["expected_rtp_9"], [0] * 9)
        # Old rounded inputs changed the output at 2.90 s (ped) and 5.02 s (stairs).
        for scenario in ("ped", "stairs"):
            with self.subTest(scenario=scenario):
                replay.record_scenario_session(self.path, scenario, 320)
                report = replay.replay_session(self.path, expected_frames=320)
                self.assertEqual(report["mismatched_frames"], 0, report["first_mismatch"])

    def test_cli_reports_first_mismatch_and_counts_frames_once(self):
        self.rows[1]["expected_mode"] = "PROBE"
        self.rows[1]["expected_rtp_9"][0] ^= 1
        self.rows[3]["expected_tremor_mask"] ^= 1
        self.write_rows(self.rows)
        stdout, _ = self.check_cli_failure(1, "--replay", str(self.path))
        report = json.loads(stdout)
        self.assertEqual(report["mismatched_frames"], 2)
        self.assertEqual(report["mismatches_by_field"], {"mode": 1, "tremor_mask": 1, "rtp_9": 1})
        self.assertEqual(report["first_mismatch"]["frame"], 2)
        self.assertEqual(report["first_mismatch"]["differences"]["mode"]["actual"], "CRUISE")
        self.assertEqual(report["tremor_match_rate"], 0.75)

    def test_reject_incomplete_or_inconsistent_sessions(self):
        for field in ("expected_tremor_mask", "expected_mode", "expected_rtp_9"):
            row = self.rows[1].copy()
            del row[field]
            self.write_rows([self.rows[0], row, *self.rows[2:]])
            _, stderr = self.check_cli_failure(2, "--replay", str(self.path))
            self.assertIn(field, stderr)
        for rows, error in (
            (self.rows[:-1], "expected 4 frames"),
            (self.rows[1:], "out-of-order"),
            (self.rows[:1] + self.rows[2:], "out-of-order"),
            (self.rows[:2] * 2, "out-of-order"),
            ([self.rows[0], dict(self.rows[1], scenario="ped")], "mixed scenario"),
            ([dict(self.rows[0], hand_yaw_deg=float("nan"))], "hand_yaw_deg"),
        ):
            self.write_rows(rows)
            with self.assertRaisesRegex(ValueError, error):
                replay.replay_session(self.path)

    def test_legacy_sessions_can_supply_an_external_frame_count(self):
        del self.rows[0]["frame_count"]
        self.write_rows(self.rows)
        self.assertEqual(replay.replay_session(self.path)["mismatched_frames"], 0)
        self.check_cli_failure(2, "--replay", str(self.path), "--frames", "5")

    def viewer_data(self, path):
        html = path.read_text(encoding="utf-8")
        self.assertNotIn("__SESSION_DATA__", html)
        self.assertIn("default-src 'none'", html)
        payload = html.split('<script id="session" type="application/json">')[1].split("</script>")[0]
        return json.loads(payload)

    def test_viewer_tracks_all_channels_and_pulse_intervals(self):
        output = self.path.parent / "view" / "glass.html"
        replay.replay_session(self.path, html_path=output)
        data = self.viewer_data(output)
        self.assertEqual(data["scenario"], "glass")
        self.assertEqual(data["period"], 0.02)
        self.assertEqual(len(data["samples"]), len(self.rows))
        for sample, row in zip(data["samples"], self.rows):
            self.assertEqual(sample["ts"], row["ts"])
            self.assertEqual(sample["yaw"], row["hand_yaw_deg"])
            self.assertEqual(sample["differences"], {})
            for key in ("mode", "tremor_mask", "rtp_9"):
                self.assertEqual(sample[key], row["expected_" + key])

    def test_viewer_on_failure_preserves_cli_status_and_escapes_data(self):
        output = self.path.with_suffix(".html")
        self.rows[1]["expected_mode"] = "</script><p>recorded text</p>"
        self.rows[1]["expected_rtp_9"][3] = 17
        self.rows[3]["expected_tremor_mask"] = 0
        self.write_rows(self.rows)
        stdout, _ = self.check_cli_failure(1, "--replay", str(self.path), "--html", str(output))
        report = json.loads(stdout)
        samples = self.viewer_data(output)["samples"]
        indices = [i for i, sample in enumerate(samples, 1) if sample["differences"]]
        self.assertEqual(indices, [2, 4])
        self.assertEqual(indices[0], report["first_mismatch"]["frame"])
        self.assertEqual(samples[1]["differences"], report["first_mismatch"]["differences"])
        self.assertEqual(samples[1]["rtp_9"][3], 0)
        self.assertNotIn("<p>recorded text</p>", output.read_text(encoding="utf-8"))

    def test_invalid_viewer_request_leaves_files_untouched(self):
        output = self.path.with_suffix(".html")
        self.check_cli_failure(2, "--html", str(output))
        self.write_rows(self.rows[:-1])
        self.check_cli_failure(2, "--replay", str(self.path), "--html", str(output))
        self.assertFalse(output.exists())
        self.write_rows(self.rows)
        other = output.with_name("previous.html")
        other.write_bytes(b"previous viewer")
        self.check_cli_failure(2, "--replay", str(self.path), "--html", str(other))
        self.assertEqual(other.read_bytes(), b"previous viewer")
        self.path.rename(output)
        original = output.read_bytes()
        self.check_cli_failure(2, "--replay", str(output), "--html", str(output))
        self.assertEqual(output.read_bytes(), original)

    def test_invalid_count_does_not_truncate_an_existing_file(self):
        original = self.path.read_bytes()
        self.check_cli_failure(2, "--record", str(self.path), "--frames", "0")
        self.assertEqual(self.path.read_bytes(), original)

    def test_cli_rejects_p99_at_the_budget(self):
        with patch.object(replay, "run_latency_benchmark", return_value={"total_p99_ms": 22.0}):
            stdout, stderr = self.check_cli_failure(1, "--json")
        self.assertEqual(json.loads(stdout)["total_p99_ms"], 22.0)
        self.assertIn("P99", stderr)
