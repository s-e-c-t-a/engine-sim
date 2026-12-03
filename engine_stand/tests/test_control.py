import unittest
from types import SimpleNamespace

from engine_stand.ecu import Controller
from engine_stand.profile import STEP_US, crank_level
from engine_stand.reflex import Reflex
from engine_stand.strategy import Setpoints, UPDATE_US


def fixture(t, slot_us):
    """Independent stimulus: 58 high/low pulses followed by two empty slots."""
    slot, pos = divmod(t, slot_us)
    return slot % 60 < 58 and pos < slot_us // 2


class ControlTests(unittest.TestCase):
    def test_wheel_geometry(self):
        for turn in (0, 360, 720):
            levels = [crank_level(turn + i * 3) for i in range(120)]
            self.assertEqual(levels, [True, False] * 58 + [False] * 4)

    def test_golden_pin_edges_without_cam(self):
        # At 500 rpm: 120 ms/rev, TDCs 60 ms apart. At 12° advance
        # discharge is 4 ms before TDC. This oracle uses no decoder code.
        hw = Reflex()
        cmd = Setpoints(12, 2000, 1500, 1_000_000)
        edges = []
        last = (0, 0)
        for t in range(0, 360_000, STEP_US):
            tooth = hw.decoder.observe(t, fixture(t, 2000))
            pins = hw.drive(t, tooth, cmd)
            self.assertEqual(hw.decoder.synced, t >= 240_000)
            value = (pins.coils, pins.injectors)
            if value != last:
                edges.append((t - 240_000, *value))
                last = value
        self.assertEqual(hw.decoder.status(359_900).rpm, 500)
        self.assertEqual(edges, [
            (30_000, 0, 6), (31_500, 0, 0), (54_000, 6, 0), (56_000, 0, 0),
            (90_000, 0, 9), (91_500, 0, 0), (114_000, 9, 0), (116_000, 0, 0),
        ])

    def test_loss_and_reacquisition(self):
        ecu = Controller()
        for t in range(0, 730_000, STEP_US):
            ckp = fixture(t, 2000) and not 295_000 <= t < 480_000
            pins, status = ecu.step(t, ckp)
            if t == 294_000:
                self.assertTrue(status.synced)
            if 310_000 <= t < 600_000:
                self.assertFalse(status.synced)
                self.assertEqual((pins.coils, pins.injectors), (0, 0))
            if t >= 720_000:
                self.assertTrue(status.synced)
                self.assertEqual(status.rpm, 500)

    def test_no_lock_on_uniform_wheel(self):
        ecu = Controller()
        for t in range(0, 350_000, STEP_US):
            pins, status = ecu.step(t, t % 2000 < 1000)
            self.assertFalse(status.synced)
            self.assertEqual((pins.coils, pins.injectors), (0, 0))

    def test_skip_strategy_during_pulse_then_expire(self):
        reference, stalled = Controller(), Controller()
        missed = expires = finish = None
        before = None
        reference_kept_firing = False
        for t in range(0, 1_000_000, STEP_US):
            ckp = fixture(t, 2100)
            ref, _ = reference.step(t, ckp)
            if (missed is None and t % UPDATE_US == 0 and before is not None
                    and before.injectors and ref.injectors):
                missed = t
                assert stalled.command is not None
                expires = stalled.command.valid_until_us
            pins, status = stalled.step(t, ckp, run_strategy=missed is None)
            if expires is None or t < expires:
                self.assertEqual(pins, ref)
            if missed is not None and finish is None and not pins.injectors:
                finish = t
                self.assertEqual(ref.injectors, 0)
            if expires is not None and t >= expires:
                self.assertTrue(status.synced)
                assert before is not None
                self.assertFalse((pins.coils & ~before.coils) or (pins.injectors & ~before.injectors))
                reference_kept_firing |= bool(ref.coils)
            before = pins
        self.assertIsNotNone(missed, "test must interrupt a scheduled strategy update mid-pulse")
        self.assertIsNotNone(finish)
        self.assertTrue(reference_kept_firing)

    def test_injection_uses_cycle_budget_and_latches_width(self):
        hw = Reflex()
        hw.decoder.synced = True
        hw.decoder.period = 100
        long = Setpoints(12, 2000, 99_000, 50_000)
        shorter = Setpoints(12, 500, 500, 50_000)
        # 90° before pair 2/3 TDC (slot 15). Replacing setpoints cannot
        # stretch/shorten this pulse; local limit operates without firmware.
        for t in range(0, 6200, STEP_US):
            pins = hw.drive(t, 15 if t == 0 else None, long if t == 0 else shorter)
            self.assertEqual(pins.injectors, 6 if t < 5900 else 0)
            if t == 0:
                self.assertEqual(hw.injector_requested_us, 99000)
                self.assertEqual(hw.injector_scheduled_us, 5900)
                self.assertTrue(hw.injection_limited)

    def test_sequential_dose_above_four_ms_and_expired_strategy(self):
        hw = Reflex()
        hw.decoder.synced = True
        hw.decoder.period = 1000
        cam = SimpleNamespace(phase_synced=True, half=0, revolutions=4)
        cmd = Setpoints(12, 2000, 3500, 1000)
        for t in range(0, 7200, STEP_US):
            pins = hw.drive(t, 45 if t == 0 else None, cmd, cam)
            self.assertEqual(pins.injectors, 2 if t < 7000 else 0)
            if t == 0:
                self.assertEqual(hw.injector_requested_us, 7000)
                self.assertEqual(hw.injector_scheduled_us, 7000)
                self.assertFalse(hw.injection_limited)

    def test_long_injection_clears_on_crank_loss_and_reports_overlap(self):
        hw = Reflex()
        hw.decoder.synced = True
        hw.decoder.period = 1000
        cmd = Setpoints(12, 2000, 10000, 100000)
        self.assertEqual(hw.drive(0, 15, cmd).injectors, 6)
        hw.drive(5000, 15, cmd)
        self.assertTrue(hw.injection_limited)
        self.assertEqual(hw.injector_scheduled_us, 0)
        hw.decoder.synced = False
        self.assertEqual(hw.drive(5100, None, cmd).injectors, 0)

    def test_long_pulse_uses_virtual_time_without_counter_wrap(self):
        hw = Reflex()
        hw.decoder.synced = True
        hw.decoder.period = 1000
        cam = SimpleNamespace(phase_synced=True, half=0, revolutions=4)
        now = 1_000_000_000_000
        cmd = Setpoints(12, 2000, 40000, now + 1000)
        self.assertEqual(hw.drive(now, 45, cmd, cam).injectors, 2)
        self.assertEqual(hw.injector_scheduled_us, 80000)
        self.assertFalse(hw.injection_limited)
        for dt in (1000, 65536, 79900):
            self.assertEqual(hw.drive(now + dt, None, cmd, cam).injectors, 2)
        self.assertEqual(hw.drive(now + 80000, None, cmd, cam).injectors, 0)


if __name__ == "__main__":
    unittest.main()
