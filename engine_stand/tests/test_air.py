import math
from functools import partial
import unittest
from unittest.mock import patch

from engine_stand.air_charge import (FuelModel, LoadSample, SpeedDensity, SteadyMaf,
                                    decode_air_sample)
from engine_stand.ecu import Controller
from engine_stand.profile import PROFILE_ID, STEP_US
from engine_stand.reflex import Decoder
from engine_stand.sensors import (ADC_MAX, AirSource, LinearCalibration, MapSensorModel, RawAirSample,
                                  WidebandSensorModel, adc_voltage)
from engine_stand.strategy import Status, TransientFuel, calculate
from engine_stand import wire


class AirSensorTests(unittest.TestCase):
    def test_overrun_cut_has_hysteresis_and_recovers_independently_of_map(self):
        ecu = Controller()
        with patch.object(Decoder, "status") as decoder_status:
            def sample(t, rpm, throttle, map_adc=690):
                decoder_status.return_value = Status(True, rpm, 0)
                return ecu.step(t, False, sensors=RawAirSample(
                    AirSource.MAP, map_adc, 2048, throttle))[1]

            self.assertFalse(sample(0, 1700, 468).overrun_cut)
            vacuum_adc = MapSensorModel().sample(0, 6.3, 298.15, 0).load_adc
            coast = sample(10_000, 3500, 468, map_adc=vacuum_adc)
            self.assertTrue(coast.overrun_cut)
            self.assertFalse(coast.sensor_fault)
            self.assertEqual(ecu.command.injector_us, 0)
            self.assertGreater(ecu.command.dwell_us, 0)
            both = sample(20_000, 1800, 510, map_adc=0)
            self.assertTrue(both.overrun_cut)
            self.assertTrue(both.sensor_fault)
            self.assertFalse(sample(30_000, 1300, 468).overrun_cut)
            self.assertGreater(ecu.command.injector_us, 0)
            self.assertTrue(sample(40_000, 3500, 468).overrun_cut)
            self.assertFalse(sample(50_000, 3500, 700).overrun_cut)
            self.assertTrue(sample(60_000, 3500, 468).overrun_cut)
            broken = sample(70_000, 3500, 0, map_adc=0)
            self.assertFalse(broken.overrun_cut)
            self.assertTrue(broken.sensor_fault)

    def test_sensor_calibration_can_be_replaced_without_changing_fuel_logic(self):
        calibration = LinearCalibration(20, .5, 115, 4.5)
        raw = MapSensorModel(calibration=calibration).sample(0, 60, 298.15, .1)
        ecu = Controller(sensor_decoder=partial(decode_air_sample, calibration=calibration))
        _, status = ecu.step(0, True, sensors=raw)
        self.assertAlmostEqual(status.load.manifold_kpa, 60, delta=.015)
        self.assertFalse(status.sensor_fault)

    def test_sensor_voltage_adc_and_ecu_conversion(self):
        sensor = MapSensorModel(map_tau_s=0, iat_tau_s=0)
        for pressure, voltage, indicated in ((6.3, .3, 10), (15, .45, 15), (30, 1.1, 30),
                                              (55, 2.45, 55), (101.325, 4.9, 100)):
            raw = sensor.sample(0, pressure, 298.15, .5)
            self.assertAlmostEqual(adc_voltage(raw.load_adc), voltage, delta=.001)
            measured = decode_air_sample(raw)
            self.assertFalse(measured.fault)
            self.assertAlmostEqual(measured.manifold_kpa, indicated, delta=.021)
            self.assertAlmostEqual(measured.temperature_k, 298.15, delta=.02)
            self.assertAlmostEqual(measured.throttle, .5, delta=.0002)

    def test_pressure_response_is_in_physical_time(self):
        sensor = MapSensorModel(map_tau_s=.01)
        sensor.sample(0, 20, 298.15, 0)
        raw = sensor.sample(10_000, 100, 298.15, 1)
        self.assertAlmostEqual(decode_air_sample(raw).manifold_kpa,
                               100 - 80 / math.e, delta=.012)

    def test_circuit_fault_cuts_requested_fuel_and_recovers(self):
        for adc, reason in ((0, "load_circuit_low"), (ADC_MAX, "load_circuit_high")):
            with self.subTest(adc=adc):
                ecu = Controller()
                healthy = MapSensorModel().sample(0, 6.3, 298.15, 0)
                self.assertEqual(healthy.load_adc, 246)
                _, normal = ecu.step(0, True, sensors=healthy)
                self.assertFalse(normal.sensor_fault)
                fault = RawAirSample(AirSource.MAP, adc, healthy.iat_adc, healthy.tps_adc)
                _, bad = ecu.step(10_000, True, sensors=fault)
                self.assertEqual(bad.load.fault, reason)
                self.assertIsNone(bad.load.manifold_kpa)
                self.assertTrue(bad.sensor_fault)
                self.assertEqual(bad.cycle_fuel_mg, 0)
                self.assertEqual(ecu.command.injector_us, 0)
                _, recovered = ecu.step(20_000, True, sensors=healthy)
                self.assertFalse(recovered.sensor_fault)
                self.assertGreater(recovered.cycle_fuel_mg, 0)

    def test_maf_adc_is_never_silently_decoded_as_map(self):
        reading = decode_air_sample(RawAirSample(AirSource.MAF, 2048, 2048, 410))
        self.assertEqual(reading.fault, "unsupported_air_sensor")
        self.assertIsNone(reading.manifold_kpa)
        self.assertEqual(calculate(0, Status(True, 1500, 0, load=reading)).injector_us, 0)


class AirChargeTests(unittest.TestCase):
    def test_ideal_gas_charge_and_per_revolution_fuel(self):
        estimator = SpeedDensity(cylinder_m3=.0004, volumetric_efficiency=.8)
        load = LoadSample(100, 1, 300)
        air = estimator.estimate_mg(3000, load)
        self.assertAlmostEqual(air, 371.5961214654822)
        fuel = FuelModel(stoich_afr=14.7, target_lambda=1)
        cmd = calculate(0, Status(True, 3000, 0, load=load), estimator=estimator, fuel=fuel)
        self.assertAlmostEqual(cmd.cycle_fuel_mg, air / 14.7)
        # Native injector is 3.2 mg/ms. Two doses must deliver the cycle mass.
        self.assertAlmostEqual(cmd.injector_us * 2 * .0032, cmd.cycle_fuel_mg, delta=.0032)

    def test_pressure_temperature_and_rpm_effects(self):
        estimator = SpeedDensity()
        low = estimator.estimate_mg(1500, LoadSample(20, .1, 300))
        high = estimator.estimate_mg(1500, LoadSample(100, 1, 300))
        self.assertAlmostEqual(high / low, 5)
        self.assertAlmostEqual(estimator.estimate_mg(4000, LoadSample(100, 1, 300)), high)
        self.assertAlmostEqual(estimator.estimate_mg(1500, LoadSample(100, 1, 330)), high / 1.1)

    def test_maf_estimator_uses_same_fuel_and_scheduling_contract(self):
        # 20 g/s / (3000/120 cycles/s * 4 cylinders) = .2 g per cylinder/cycle.
        load = LoadSample(None, .5, source=AirSource.MAF, mass_flow_g_s=20)
        cmd = calculate(0, Status(True, 3000, 0, load=load), estimator=SteadyMaf())
        self.assertEqual(cmd.air_charge_mg, 200)
        self.assertGreater(cmd.injector_us, 0)
        self.assertFalse(cmd.sensor_fault)


class WidebandSensorTests(unittest.TestCase):
    def test_hot_probe_lags_and_saturates_during_fuel_cut(self):
        sensor = WidebandSensorModel()
        self.assertIsNone(sensor.advance(None, .08))
        self.assertEqual(sensor.advance(1.0, .08), 1.0)
        expected = 1.0 + (10.12 - 1.0) * (1 - 1 / math.e)
        for inlet, seconds, outlet in ((math.inf, .08, expected), (math.inf, 4, 10.12), (.6, 4, .75)):
            measured = sensor.advance(inlet, seconds)
            assert measured is not None
            self.assertAlmostEqual(measured, outlet)


class TransientFuelTests(unittest.TestCase):
    def test_map_rise_adds_bounded_fuel_then_returns_to_base(self):
        trim = TransientFuel(max_fraction=.2, decay_s=.030)
        idle = Status(True, 1500, 0, load=LoadSample(25, .02))
        opening = Status(True, 1500, 0, load=LoadSample(45, .2))
        self.assertEqual(trim.apply(0, idle, calculate(0, idle)), calculate(0, idle))
        base = calculate(10_000, opening)
        boosted = trim.apply(10_000, opening, base)
        self.assertAlmostEqual(boosted.transient_fuel_mg, base.cycle_fuel_mg * .2)
        self.assertGreater(boosted.injector_us, base.injector_us)
        self.assertEqual(boosted.advance_deg, base.advance_deg)
        self.assertEqual(boosted.target_lambda, base.target_lambda)
        for t in range(20_000, 190_000, 10_000):
            base = calculate(t, opening)
            held = trim.apply(t, opening, base)
            self.assertLessEqual(held.transient_fuel_mg, boosted.transient_fuel_mg)
            boosted = held
        self.assertEqual(held, base)

    def test_overrun_recovery_and_slow_opening_leave_no_stale_addition(self):
        ecu = Controller(transient_fuel=TransientFuel(max_fraction=.25, decay_s=.04))
        with patch.object(Decoder, "status", return_value=Status(True, 3000, 0)):
            _, start = ecu.step(0, False, load=LoadSample(30, .05))
            _, raised = ecu.step(10_000, False, load=LoadSample(44, .7))
            _, cut = ecu.step(20_000, False, load=LoadSample(15, .02))
            _, recovered = ecu.step(30_000, False, load=LoadSample(45, .04))
            _, slow = ecu.step(40_000, False, load=LoadSample(50, .042))
        self.assertEqual(start.transient_fuel_mg, 0)
        self.assertGreater(raised.transient_fuel_mg, 0)
        self.assertTrue(cut.overrun_cut)
        self.assertEqual(cut.cycle_fuel_mg, 0)
        self.assertEqual(cut.transient_fuel_mg, 0)
        self.assertFalse(recovered.overrun_cut)
        self.assertGreater(recovered.cycle_fuel_mg, 0)
        self.assertEqual(recovered.transient_fuel_mg, 0)
        self.assertEqual(slow.transient_fuel_mg, 0)

    def test_base_high_load_enrichment_and_sensor_fault_supersede_addition(self):
        trim = TransientFuel(max_fraction=.25, decay_s=.020)
        idle = Status(True, 1500, 0, load=LoadSample(25, .02))
        opening = Status(True, 1500, 0, load=LoadSample(45, .2))
        high = Status(True, 1500, 0, load=LoadSample(80, .7))
        bad = Status(True, 1500, 0, load=LoadSample(None, .7, fault="load_circuit_high"))
        trim.apply(0, idle, calculate(0, idle))
        self.assertGreater(trim.apply(10_000, opening, calculate(10_000, opening)).transient_fuel_mg, 0)
        high_base = calculate(20_000, high)
        self.assertEqual(trim.apply(20_000, high, high_base), high_base)
        fault_base = calculate(30_000, bad)
        self.assertEqual(trim.apply(30_000, bad, fault_base), fault_base)
        recovered = calculate(40_000, opening)
        self.assertEqual(trim.apply(40_000, opening, recovered), recovered)


class AirProtocolTests(unittest.TestCase):
    def test_overrun_status_survives_wire_without_setting_sensor_fault(self):
        server = wire.Session()
        peer = ("127.0.0.1", 12345)
        link = wire.Link.__new__(wire.Link)
        link.cam, link.version, link.air_source, link.seq = False, 4, AirSource.MAP, 1

        def exchange(kind, payload):
            request = wire.packet(kind, 77, link.seq, payload, version=4)
            return server.reply(request, peer)[wire.HEADER.size:]

        server.reply(wire.packet(wire.OPEN, 77, 0, wire.CONFIG.pack(PROFILE_ID, STEP_US),
                                 version=4), peer)
        link._exchange = exchange
        with patch.object(Decoder, "status", return_value=Status(True, 2600, 0)):
            _, status = link.step(0, False, sensors=RawAirSample(AirSource.MAP, 690, 2048, 468))
        self.assertTrue(status.overrun_cut)
        self.assertFalse(status.sensor_fault)
        self.assertEqual(status.cycle_fuel_mg, 0)

    def test_adc_validation_retry_and_fuel_diagnostics(self):
        server = wire.Session()
        peer = ("127.0.0.1", 12345)
        def packet(kind, seq, body):
            return wire.packet(kind, 77, seq, body, version=4)
        server.reply(packet(wire.OPEN, 0, wire.CONFIG.pack(PROFILE_ID, STEP_US)), peer)
        with patch.object(server.controller, "step", wraps=server.controller.step) as step:
            for source, adc in ((1, 4096), (0, 2048), (255, 2048)):
                bad = packet(wire.TICK, 1, wire.SENSOR_SAMPLE.pack(0, 1, 2, source, adc, 2048, 410))
                reply = server.reply(bad, peer)
                self.assertEqual(wire.header(reply, version=4), (wire.ERROR, 77, 1))
            step.assert_not_called()
            good = packet(wire.TICK, 1, wire.SENSOR_SAMPLE.pack(0, 1, 2, 1, 2048, 2048, 410))
            reply = server.reply(good, peer)
            self.assertEqual(server.reply(good, peer), reply)
            step.assert_called_once_with(0, True, cam=None,
                                        sensors=RawAirSample(AirSource.MAP, 2048, 2048, 410))
            air, fuel, target, fault = wire.FUEL_PLAN.unpack_from(
                reply, wire.HEADER.size + wire.PINS.size + wire.CAM_PHASE.size + wire.INJECTION_PLAN.size)
            self.assertGreater(air, 0)
            self.assertGreater(fuel, 0)
            self.assertEqual((target, fault), (10000, 0))


if __name__ == "__main__":
    unittest.main()
