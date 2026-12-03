"""Exercise the same UDP ECU binary interface with the C++ plant."""
from array import array
import json
import os
from pathlib import Path
import re
import sys
import tempfile
import unittest
import wave

from engine_stand import revs
from engine_stand.ecu import Controller
from engine_stand.native_model import NativeEngine
from engine_stand.profile import Outputs
from engine_stand.run import Experiment, Scenario, advance
from engine_stand.tests.test_demo import demo

_LIB = os.environ.get("STAND_NATIVE_LIB")


@unittest.skipUnless(_LIB, "set STAND_NATIVE_LIB to the built engine-sim-stand library")
class NativeAcceptance(unittest.TestCase):
    def test_outside_air_temperature_changes_physical_plenum_temperature(self):
        assert _LIB is not None
        temperatures = []
        for celsius in (10, 60):
            with NativeEngine(Path(_LIB), 0) as engine:
                engine.set_intake_temperature(celsius)
                for _ in range(5000):
                    engine.advance(Outputs(), True, 3)
                temperatures.append(engine.state.manifold_kelvin)
        self.assertGreater(temperatures[1] - temperatures[0], 10)

    def test_map_sensor_udp_cam_and_retry_are_deterministic(self):
        assert _LIB is not None
        with tempfile.TemporaryDirectory() as d:
            first, retry = Path(d) / "map.csv", Path(d) / "map-retry.csv"
            flags = ("--native", _LIB, "--air-source", "map", "--cam",
                     "--duration-ms", "7000", "--fuel-cut-ms", "5000", "--load-step-nm", "0")
            baseline = demo(*flags, "--trace", str(first))
            repeated = demo(*flags, "--trace", str(retry), "--drop-reply", "12001")
            self.assertEqual(first.read_bytes(), retry.read_bytes())
            summary = json.loads(baseline.stdout)
            self.assertEqual(summary, json.loads(repeated.stdout))
            self.assertEqual(summary["air_source"], "map")
            self.assertFalse(summary["final_sensor_fault"])
            self.assertGreater(summary["rpm_fuel_cut"], 1000)
            self.assertLess(summary["first_phase_sync_us"], 1_500_000)
            self.assertGreater(summary["unassisted_burns"], 100)
            import csv
            with first.open() as stream:
                rows = csv.DictReader(stream)
                row = next(rows)
                # KOEO pressure reaches the ECU through a real voltage/code conversion.
                self.assertEqual(row["load_adc"], "3947")
                self.assertAlmostEqual(float(row["map_sensor_kpa"]), 101.325, delta=.012)

    def test_rev_demo_reaches_both_plateaus_and_returns_to_idle(self):
        assert _LIB is not None
        scenario = Scenario(duration_ms=revs.DURATION_MS, fuel_cut_ms=revs.FUEL_CUT_MS,
                            load_step_nm=0.0, rev_demo=True)
        ecu = Controller(calculate=revs.calculate_setpoints)
        with NativeEngine(Path(_LIB), 0) as engine:
            run = Experiment(scenario, ecu.step, engine=engine, set_throttle=engine.set_throttle)
            for time_ms, target in ((5800, 1500), (11000, 2500), (18000, 4000), (21800, 1500)):
                steps = (time_ms * 1000 - engine.time_us) // 100
                advance(run, steps, 0)
                self.assertAlmostEqual(engine.rpm, target, delta=100)
                self.assertTrue(run.status.synced)
            advance(run, run.remaining, 0)
            self.assertLess(engine.rpm, 1)
            self.assertFalse(run.status.synced)

    def assert_self_running(self, summary):
        self.assertEqual(summary["backend"], "engine-sim")
        self.assertLess(summary["first_sync_us"], 1_500_000)
        self.assertGreater(summary["rpm_fuel_cut"], 450)
        self.assertGreater(summary["unassisted_burns"], 10)
        self.assertTrue(all(count > 0 for count in summary["burns_by_cylinder"]))
        self.assertLess(summary["final_rpm"], 1)
        self.assertFalse(summary["final_sync"])

    def test_native_plant_roundtrip_and_replay(self):
        assert _LIB is not None
        with tempfile.TemporaryDirectory() as d:
            folder = Path(d)
            trace1, trace2 = folder / "first.csv", folder / "second.csv"
            first = demo("--native", _LIB, "--trace", str(trace1), "--record", d)
            second = demo("--native", _LIB, "--trace", str(trace2), "--drop-reply", "12001")
            summary = json.loads(first.stdout)
            self.assert_self_running(summary)
            self.assertEqual(summary, json.loads(second.stdout))
            self.assertEqual(trace1.read_bytes(), trace2.read_bytes())
            self.assertRegex(second.stderr, r"UDP retries=[1-9]")

            with wave.open(str(folder / "engine.wav"), "rb") as wav:
                self.assertEqual((wav.getnchannels(), wav.getsampwidth(), wav.getframerate()), (1, 2, 44100))
                self.assertLessEqual(abs(wav.getnframes() - 5 * 44100), 1)
                pcm = array("h")
                pcm.frombytes(wav.readframes(wav.getnframes()))
                if sys.byteorder == "big":
                    pcm.byteswap()
                self.assertGreater(max(map(abs, pcm)), 100)
            html = (folder / "replay.html").read_text(encoding="utf-8")
            payload = re.search(r'<script type="application/json" id="recording">(.*?)</script>', html)
            assert payload is not None
            frames = json.loads(payload[1])["frames"]
            self.assertEqual((frames[0]["t"], frames[-1]["t"]), (0, 5_000_000))
            self.assertGreater(max(f["piston"][0] for f in frames) - min(f["piston"][0] for f in frames), 70)
            self.assertGreater(max(max(f["pressure"]) for f in frames if 1_500_000 < f["t"] < 3_000_000), 500)
            self.assertTrue(any(f["burn"] for f in frames))
            self.assertTrue(all(f["fuel"] == frames[-1]["fuel"] for f in frames if f["t"] >= 3_000_000))

    def test_other_phase_and_disabled_injection(self):
        assert _LIB is not None
        alt = demo("--native", _LIB, "--phase-deg", "360")
        self.assert_self_running(json.loads(alt.stdout))
        off = demo("--native", _LIB, "--fuel-cut-ms", "0", "--duration-ms", "3000")
        summary = json.loads(off.stdout)
        self.assertIsNotNone(summary["first_sync_us"])  # CKP still works
        self.assertEqual(summary["fuel_mg"], 0)
        self.assertEqual(summary["burns_by_cylinder"], [0] * 4)
        self.assertLess(summary["final_rpm"], 1)

    def test_fixed_step_and_injector_channel_mass(self):
        assert _LIB is not None
        with NativeEngine(Path(_LIB), 180) as engine:
            self.assertAlmostEqual(engine.angle, 180)
            self.assertAlmostEqual(engine.rpm, 0)
            for _ in range(10):
                self.assertEqual(engine.advance(Outputs(injectors=0b0110), False, 0), 0)
            self.assertAlmostEqual(engine.state.fuel_mg, 6.4)
            self.assertEqual(engine.time_us, 1000)
            self.assertGreater(len(engine.drain_pcm()), 0)
            self.assertEqual(engine.drain_pcm(), b"")


if __name__ == "__main__":
    unittest.main()
