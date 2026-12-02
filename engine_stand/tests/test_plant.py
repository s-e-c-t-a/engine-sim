import unittest

from engine_stand.ecu import Controller
from engine_stand.plant import Cylinder, Engine
from engine_stand.profile import Outputs
from engine_stand.run import Experiment, Scenario, advance


class PlantTests(unittest.TestCase):
    def test_still_at_rest(self):
        engine = Engine(93)
        level = engine.ckp
        for _ in range(500):
            engine.advance(Outputs(), starter=False, load_nm=3.0)
        self.assertEqual((engine.angle, engine.rpm, engine.ckp), (93, 0, level))

    def test_engine_clock_waits_for_matching_answer(self):
        def no_answer(t, ckp):
            raise TimeoutError("no response")
        run = Experiment(Scenario(), no_answer)
        with self.assertRaises(TimeoutError):
            run.step()
        self.assertEqual((run.engine.time_us, run.engine.angle, run.engine.omega), (0, 0, 0))

    def test_spark_requires_dwell_charge_and_compression(self):
        cyl = Cylinder(charge_mg=5.0)
        self.assertFalse(cyl.spark(348, 0, 2000))   # wrong half-cycle
        self.assertFalse(cyl.spark(708, 0, 100))    # too little dwell
        self.assertTrue(cyl.spark(708, 0, 2000))
        self.assertFalse(cyl.spark(708, 0, 2000))   # consumed charge
        self.assertEqual(cyl.torque(710), 0)
        self.assertGreater(cyl.torque(760), 0)
        self.assertEqual(cyl.torque(900), 0)

    def test_acceptance_both_hidden_phases(self):
        for initial in (0, 360):
            with self.subTest(initial=initial):
                run = Experiment(Scenario(initial_angle=initial), Controller().step)
                advance(run, run.remaining, 0)
                self.assertIsNotNone(run.first_sync_us)
                assert run.first_sync_us is not None
                self.assertLess(run.first_sync_us, run.scenario.starter_ms * 1000)
                self.assertGreater(run.unassisted_burns, 10)
                self.assertTrue(all(n > 0 for n in run.burns))
                assert run.rpm_at_cut is not None
                self.assertGreater(run.rpm_at_cut, 450)   # faster than starter no-load speed
                self.assertEqual(run.engine.rpm, 0)
                self.assertFalse(run.status.synced)

    def test_no_self_running_with_disconnected_actuator(self):
        for disconnect_coils in (True, False):
            with self.subTest(disconnect_coils=disconnect_coils):
                ecu = Controller()
                def disconnected(t, ckp):
                    pins, status = ecu.step(t, ckp)
                    return (Outputs(0, pins.injectors) if disconnect_coils
                            else Outputs(pins.coils, 0)), status
                run = Experiment(Scenario(duration_ms=3000), disconnected)
                advance(run, run.remaining, 0)
                self.assertIsNotNone(run.first_sync_us)  # real teeth while cranking
                self.assertEqual(run.burns, [0, 0, 0, 0])
                self.assertEqual(run.engine.rpm, 0)

    def test_increasing_load_reduces_speed(self):
        speeds = []
        for extra in (0.0, 4.0):
            run = Experiment(Scenario(duration_ms=2400, load_step_nm=extra), Controller().step)
            advance(run, run.remaining, 0)
            speeds.append(run.engine.rpm)
        self.assertGreater(speeds[0], speeds[1] + 10)


if __name__ == "__main__":
    unittest.main()
