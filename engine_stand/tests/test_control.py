import unittest

from engine_stand.ecu import Controller
from engine_stand.profile import STEP_US, crank_level
from engine_stand.reflex import CoilTimer, Reflex
from engine_stand.strategy import Setpoints, Status, UPDATE_US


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
            hw.decoder.observe(t, fixture(t, 2000))
            pins = hw.drive(t, hw.decoder.status(t), cmd)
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

    def test_spark_tracks_angle_after_dwell_starts_without_a_tooth_trigger(self):
        hw = Reflex()
        cmd = Setpoints(12.5, 2000, 0, 10_000)
        changed = Setpoints(19.5, 2000, 0, 10_000)
        for t, angle_d10, rpm, expected in (
            (0, 1550, 1000, 0), (100, 1560, 1000, 4), (800, 1640, 1700, 4),
            (1000, 1670, 1700, 4), (1100, 1680, 1700, 0), (1200, 1690, 1700, 0),
        ):
            status = Status(True, rpm, angle_d10, phase_d10=angle_d10)
            self.assertEqual(hw.drive(t, status, cmd if t < 800 else changed).coils,
                             expected)
        self.assertEqual(hw.coils[2].last_dwell_us, 1000)
        self.assertEqual(hw.coils[2].advance_deg, 12.5)

    def test_retarded_spark_can_cross_mechanical_zero_during_dwell(self):
        coil = CoilTimer()
        cmd = Setpoints(-3, 2000, 0, 10_000)
        for t, angle_d10, expected in ((0, 3540, True), (900, 3598, True),
                                       (1000, 4, True), (1500, 34, False)):
            self.assertEqual(coil.drive(t, 0, Status(True, 1000, angle_d10), cmd), expected)

    def test_long_phased_dwell_ignores_target_on_previous_revolution(self):
        coil = CoilTimer()
        cmd = Setpoints(36, 3500, 0, 10_000)
        # At 20,000 rpm each 500 us advances the shaft by 60 degrees.
        # The same crank angle occurs at 500 us and at the scheduled 3500 us.
        for t in range(0, 3501, 500):
            phase_d10 = 2640 + t * 12 // 10
            status = Status(True, 20_000, phase_d10 % 3600, phase_d10 if t < 1000 else None)
            self.assertEqual(coil.drive(t, 0, status, cmd), t < 3500, f"{t=}")
        self.assertEqual(coil.last_dwell_us, 3500)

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
        hw = Reflex(injector_sample_us=STEP_US)
        long = Setpoints(12, 2000, 99_000, 50_000)
        shorter = Setpoints(12, 500, 500, 50_000)
        # 90° before pair 2/3 TDC. Replacing setpoints cannot
        # stretch/shorten this pulse; local limit operates without firmware.
        status = Status(True, 10_000, 900)
        for t in range(0, 6200, STEP_US):
            pins = hw.drive(t, status, long if t == 0 else shorter)
            self.assertEqual(pins.injectors, 6 if t < 5900 else 0)
            if t == 0:
                self.assertEqual(hw.injector_requested_us, 99000)
                self.assertEqual(hw.injector_scheduled_us, 5900)
                self.assertTrue(hw.injection_limited)

    def test_sequential_dose_above_four_ms_and_expired_strategy(self):
        hw = Reflex()
        status = Status(True, 1000, 2700, phase_d10=2700)
        cmd = Setpoints(12, 2000, 3500, 1000)
        for t in range(0, 7200, STEP_US):
            pins = hw.drive(t, status, cmd)
            self.assertEqual(pins.injectors, 2 if t < 7000 else 0)
            if t == 0:
                self.assertEqual(hw.injector_requested_us, 7000)
                self.assertEqual(hw.injector_scheduled_us, 7000)
                self.assertFalse(hw.injection_limited)

    def test_long_injection_clears_on_crank_loss_and_reports_overlap(self):
        hw = Reflex()
        cmd = Setpoints(12, 2000, 10000, 100000)
        self.assertEqual(hw.drive(0, Status(True, 1000, 900), cmd).injectors, 6)
        hw.drive(100, Status(True, 1000, 902), cmd)
        hw.drive(2500, Status(True, 1000, 2680), cmd)
        hw.drive(4900, Status(True, 1000, 880), cmd)
        hw.drive(5000, Status(True, 1000, 900), cmd)
        self.assertTrue(hw.injection_limited)
        self.assertEqual(hw.injector_scheduled_us, 0)
        self.assertEqual(hw.drive(5100, Status(False, 0, 0), cmd).injectors, 0)

    def test_long_pulse_uses_virtual_time_without_counter_wrap(self):
        hw = Reflex()
        status = Status(True, 1000, 2700, phase_d10=2700)
        now = 1_000_000_000_000
        cmd = Setpoints(12, 2000, 40000, now + 1000)
        self.assertEqual(hw.drive(now, status, cmd).injectors, 2)
        self.assertEqual(hw.injector_scheduled_us, 80000)
        self.assertFalse(hw.injection_limited)
        for dt in (1000, 65536, 79900):
            self.assertEqual(hw.drive(now + dt, status, cmd).injectors, 2)
        self.assertEqual(hw.drive(now + 80000, status, cmd).injectors, 0)

    def test_fractional_injection_angle_and_safe_fallback_to_paired(self):
        hw = Reflex()
        cmd = Setpoints(12, 2000, 400, 100_000,
                        sequential_injection_deg=35.5, paired_injection_deg=20)
        self.assertEqual(hw.drive(0, Status(True, 1000, 1440, 1440), cmd).injectors, 0)
        self.assertEqual(hw.drive(100, Status(True, 1000, 1447, 1447), cmd).injectors, 4)
        self.assertEqual(hw.injector_scheduled_us, 800)
        self.assertEqual(hw.drive(300, Status(True, 1000, 1500), cmd).injectors, 4)
        # Cylinder 2 did not get the preceding phased pulse. Only 3 is inhibited.
        self.assertEqual(hw.drive(1000, Status(True, 1000, 1600), cmd).injectors, 2)
        self.assertTrue(hw.injection_limited)
        self.assertEqual(hw.injector_scheduled_us, 400)
        hw.drive(40_000, Status(True, 1000, 3500), cmd)
        hw.drive(50_000, Status(True, 1000, 1560), cmd)
        self.assertEqual(hw.drive(51_000, Status(True, 1000, 1600), cmd).injectors, 2)
        self.assertTrue(hw.injection_limited)
        hw.drive(74_000, Status(True, 1000, 3500), cmd)
        hw.drive(85_000, Status(True, 1000, 1560), cmd)
        self.assertEqual(hw.drive(86_000, Status(True, 1000, 1600), cmd).injectors, 6)
        self.assertEqual(hw.injector_scheduled_us, 400)

    def test_injection_phase_update_applies_to_the_next_cycle(self):
        hw = Reflex()
        original = Setpoints(12, 2000, 500, 100_000, paired_injection_deg=90)
        updated = Setpoints(12, 2000, 500, 100_000, paired_injection_deg=30)
        self.assertEqual(hw.drive(0, Status(True, 1000, 890), original).injectors, 0)
        self.assertEqual(hw.drive(200, Status(True, 1000, 905), updated).injectors, 6)
        self.assertEqual(hw.drive(12_000, Status(True, 1000, 1500), updated).injectors, 0)
        hw.drive(45_000, Status(True, 1000, 3500), updated)
        self.assertEqual(hw.drive(70_000, Status(True, 1000, 1500), updated).injectors, 6)

    def test_injection_crosses_cycle_zero_once(self):
        hw = Reflex()
        cmd = Setpoints(12, 2000, 500, 300_000, sequential_injection_deg=0)
        self.assertEqual(hw.drive(0, Status(True, 1000, 3598, 7198), cmd).injectors, 0)
        self.assertEqual(hw.drive(100, Status(True, 1000, 4, 4), cmd).injectors, 1)
        self.assertEqual(hw.drive(1100, Status(True, 1000, 64, 64), cmd).injectors, 0)
        self.assertEqual(hw.drive(1200, Status(True, 1000, 70, 70), cmd).injectors, 0)

    def test_injection_keeps_low_sample_if_speed_increases(self):
        hw = Reflex(injector_sample_us=STEP_US)
        cmd = Setpoints(12, 2000, 5000, 300_000)
        self.assertEqual(hw.drive(0, Status(True, 1000, 900), cmd).injectors, 6)
        hw.drive(200, Status(True, 1000, 910), cmd)
        hw.drive(2000, Status(True, 1000, 2680), cmd)
        hw.drive(4900, Status(True, 1000, 880), cmd)
        self.assertEqual(hw.drive(5000, Status(True, 1000, 900), cmd).injectors & 6, 0)
        self.assertTrue(hw.injection_limited)

    def test_injector_deadline_uses_ecu_ticks_without_rounding_to_plant_step(self):
        cmd = Setpoints(12, 2000, 1053, 10_000, paired_injection_deg=90)
        before = Status(True, 1000, 899)
        at_start = Status(True, 1000, 900)
        for rate, duration in ((50_000_000, 52_650), (100_000_000, 105_300)):
            with self.subTest(clock_hz=rate):
                hw = Reflex(clock_hz=rate)
                start = 25_001
                end = start + duration
                self.assertEqual(hw.drive_injectors_at_tick(start - 1, before, cmd), 0)
                self.assertEqual(hw.drive_injectors_at_tick(start, at_start, cmd), 6)
                self.assertEqual(hw.injector_requested_us, 1053)
                self.assertEqual(hw.injector_scheduled_us, 1053)
                self.assertEqual(hw.drive_injectors_at_tick(end - 1, at_start, cmd), 6)
                self.assertEqual(hw.drive_injectors_at_tick(end, at_start, cmd), 0)


if __name__ == "__main__":
    unittest.main()
