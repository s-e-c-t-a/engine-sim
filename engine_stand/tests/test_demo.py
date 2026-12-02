import csv
import json
import os
from pathlib import Path
import subprocess
import sys
import tempfile
import unittest


def demo(*args, commands=None):
    return subprocess.run([sys.executable, "-m", "engine_stand", "demo", *args],
                          input=commands, capture_output=True, text=True, timeout=100, check=True)


class UdpAcceptance(unittest.TestCase):
    def test_full_trace_replay_with_lost_reply(self):
        # Set STAND_SLOW_TEST=1 for the 50-wall-second 10% run.
        with tempfile.TemporaryDirectory() as tmp:
            normal, replay = (Path(tmp) / name for name in ("normal.csv", "replay.csv"))
            baseline = demo("--speed", "100", "--trace", str(normal))
            speed = "10" if os.environ.get("STAND_SLOW_TEST") == "1" else "0"
            retry = demo("--speed", speed, "--drop-reply", "12001", "--trace", str(replay))
            self.assertRegex(retry.stderr, r"UDP retries=[1-9]")
            self.assertEqual(json.loads(baseline.stdout), json.loads(retry.stdout))
            self.assertEqual(normal.read_bytes(), replay.read_bytes())
            with normal.open(newline="") as src:
                rows = csv.DictReader(src)
                count = 0
                cut_observed = False
                for count, row in enumerate(rows, start=1):
                    self.assertEqual(int(row["t_us"]), (count - 1) * 100)
                    if int(row["t_us"]) >= 3_000_000:
                        self.assertEqual(int(row["inj_applied"]), 0)
                        cut_observed |= int(row["inj_cmd"]) != 0
            self.assertTrue(cut_observed)
            self.assertEqual(count, 50_000)
            summary = json.loads(retry.stdout)
            self.assertGreater(summary["unassisted_burns"], 10)
            self.assertEqual(summary["final_rpm"], 0)

    def test_paused_clock_steps_exactly(self):
        result = demo("--interactive", commands="s\ns 4\nspeed 10\ns 5\nq\n")
        self.assertEqual(json.loads(result.stdout)["t_us"], 1000)


if __name__ == "__main__":
    unittest.main()
