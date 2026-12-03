import json
import os
from pathlib import Path
import tempfile
import unittest

from engine_stand.ecu import Controller
from engine_stand.profile import STEP_US
from engine_stand.reflex import Decoder
from engine_stand.rtl_decoder import RtlDecoder
from engine_stand.run import Experiment, Scenario, advance
from engine_stand.tests.test_control import fixture
from engine_stand.tests.test_demo import demo


_LIB = os.environ.get("STAND_RTL_LIB")


@unittest.skipUnless(_LIB, "set STAND_RTL_LIB to the Verilator decoder library")
class RtlDecoderTests(unittest.TestCase):
    def new_decoder(self):
        decoder = RtlDecoder(Path(_LIB))
        self.addCleanup(decoder.close)
        return decoder

    def test_lock_and_tooth_timing(self):
        # Low cranking speed and fast running speed. The 100 us offset
        # supplies an initial low sample, while offset zero starts high.
        for period in (5000, 400):
            turn = 60 * period
            for offset in (0, STEP_US):
                with self.subTest(period=period, offset=offset):
                    decoder = self.new_decoder()
                    for t in range(0, offset + 3 * turn, STEP_US):
                        age = t - offset
                        level = age >= 0 and fixture(age, period)
                        tooth = decoder.observe(t, level)
                        locked = age >= 2 * turn
                        self.assertEqual(decoder.synced, locked, t)
                        slot, elapsed = divmod(age % turn, period)
                        expected = slot if locked and slot < 58 and elapsed == 0 else None
                        self.assertEqual(tooth, expected, t)
                        if tooth is not None:
                            status = decoder.status(t)
                            self.assertEqual(status.rpm, round(1_000_000 / period))
                            self.assertEqual(status.crank_d10, slot * 60)

    def test_jitter_bad_wheel_and_reacquisition(self):
        # A 1650 us pitch produces alternating 1600/1700 us sampled
        # periods. Inject an extra tooth where the fifth turn expects a
        # gap, then hold the input high long enough to trip the timeout.
        rtl = self.new_decoder()
        reference = Decoder()
        period = 1650
        turn = period * 60
        sync_edges = []
        previous = False
        for t in range(0, 13 * turn, STEP_US):
            level = (fixture(t, period) or 298 * period <= t < 298 * period + period // 2
                     or 8 * turn <= t < 10 * turn)
            expected = reference.observe(t, level)
            self.assertEqual(rtl.observe(t, level), expected, t)
            actual, target = rtl.status(t), reference.status(t)
            self.assertEqual(actual.synced, target.synced, t)
            if actual.synced != previous:
                sync_edges.append((t, actual.synced))
                previous = actual.synced
            if actual.synced:
                # Filtering in Q8 may shift the last displayed digit.
                self.assertAlmostEqual(rtl.period, reference.period, delta=0.02, msg=t)
                self.assertLessEqual(abs(actual.rpm - target.rpm), 1, t)
                error = (actual.crank_d10 - target.crank_d10 + 1800) % 3600 - 1800
                self.assertLessEqual(abs(error), 1, t)
            else:
                self.assertEqual((actual.rpm, actual.crank_d10), (0, 0), t)
        self.assertEqual([locked for _, locked in sync_edges],
                         [True, False, True, False, True])
        self.assertEqual(sync_edges[0][0], 2 * turn)
        self.assertEqual(sync_edges[1][0], 298 * period)

    def test_closed_loop_start_and_stop(self):
        ecu = Controller(decoder=self.new_decoder())
        run = Experiment(Scenario(), ecu.step)
        advance(run, run.remaining, 0)
        self.assertIsNotNone(run.first_sync_us)
        self.assertLess(run.first_sync_us, run.scenario.starter_ms * 1000)
        self.assertGreater(run.unassisted_burns, 10)
        self.assertTrue(all(run.burns))
        self.assertEqual(run.engine.rpm, 0)
        self.assertFalse(run.status.synced)

    def test_udp_retry_on_first_locked_tooth(self):
        args = ["--rtl-decoder", _LIB, "--duration-ms", "1200"]
        if native := os.environ.get("STAND_NATIVE_LIB"):
            args.extend(["--native", native])
        with tempfile.TemporaryDirectory() as folder:
            normal = Path(folder) / "normal.csv"
            retry = Path(folder) / "retry.csv"
            baseline = demo(*args, "--trace", str(normal))
            summary = json.loads(baseline.stdout)
            self.assertEqual(summary["ckp_decoder"], "verilator")
            self.assertIsNotNone(summary["first_sync_us"])
            seq = 1 + summary["first_sync_us"] // STEP_US
            repeated = demo(*args, "--trace", str(retry), "--drop-reply", str(seq))
            self.assertRegex(repeated.stderr, r"UDP retries=[1-9]")
            self.assertEqual(json.loads(repeated.stdout), summary)
            self.assertEqual(retry.read_bytes(), normal.read_bytes())
