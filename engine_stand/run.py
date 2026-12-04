"""Engine-side experiment and diagnostic trace. Neither is part of the ECU."""
from collections.abc import Callable
import csv
from dataclasses import dataclass
import math
import time
from typing import Protocol, TextIO

from . import revs
from .ecu import Controller
from .event_loop import EventLoop, SignalEdge
from .native_model import NativeEngine
from .plant import Engine
from .profile import NAME, Outputs, STEP_US
from .strategy import Status
from .sensors import AirSource, MapSensorModel, RawAirSample, adc_voltage
from .air_charge import decode_air_sample

Exchange = Callable[..., tuple[Outputs, Status]]

# Synthetic fuel-system settings for the stand, not vehicle calibration.
PUMP_TARGET_KPA = 300.0
PUMP_PRIME_THRESHOLD = 0.95
PUMP_PRIME_HOLD_US = 250_000
PUMP_PRIME_TIMEOUT_US = 2_000_000
PUMP_RUNNING_RPM = 50.0
PUMP_STOP_DELAY_US = 500_000
RAIL_PRESSURE_RISE_TAU_S = 0.35
RAIL_PRESSURE_DECAY_TAU_S = 8.0


class EngineModel(Protocol):
    @property
    def time_us(self) -> int: ...
    @property
    def angle(self) -> float: ...
    @property
    def rpm(self) -> float: ...
    @property
    def ckp(self) -> bool: ...
    @property
    def cam(self) -> bool: ...

    def advance(self, pins: Outputs, starter: bool, load_nm: float,
                ignition_on: bool = True) -> int: ...


@dataclass(frozen=True)
class StepSignals:
    pins: Outputs
    status: Status
    burn: int
    starter: bool
    load_nm: float
    throttle: float | None = None
    ignition_on: bool = True
    pump_on: bool = False
    rail_pressure_kpa: float = 0.0
    engine_mode: str = "OFF"
    cam: bool | None = None
    ckp: bool | None = None
    air_sample: RawAirSample | None = None
    edges: tuple[SignalEdge, ...] | None = None


@dataclass(frozen=True)
class DriverInputs:
    ignition_on: bool = False
    starter: bool = False
    fuel: bool = True
    load_nm: float = 3.0
    throttle: float = 0.018


@dataclass(frozen=True)
class Scenario:
    duration_ms: int = 5000
    starter_ms: int = 1500
    fuel_cut_ms: int = 3000
    initial_angle: float = 0
    load_step_nm: float = 4.0
    rev_demo: bool = False
    starter_delay_ms: int = 0
    ignition_off_ms: int | None = None
    cam: bool = False
    load_fueling: bool = False
    quick_throttle: bool = False
    air_source: AirSource | None = None
    idle_control: bool = False

    def __post_init__(self):
        if self.load_fueling and self.air_source is None:
            object.__setattr__(self, "air_source", AirSource.MAP)
        if self.idle_control and (self.air_source != AirSource.MAP or self.rev_demo):
            raise ValueError("idle control requires MAP and a driver-operated throttle")
        if (self.duration_ms <= 0 or self.starter_ms < 0 or self.fuel_cut_ms < 0 or
                self.starter_delay_ms < 0 or
                (self.ignition_off_ms is not None and
                 not 0 <= self.ignition_off_ms <= self.duration_ms)):
            raise ValueError("duration must be positive; switch times must be nonnegative")
        if not 0 <= self.initial_angle < 720:
            raise ValueError("initial angle must be in [0, 720) degrees")
        if not math.isfinite(self.load_step_nm) or self.load_step_nm < 0:
            raise ValueError("load step must be finite and nonnegative")


class Experiment:
    def __init__(self, scenario: Scenario, exchange: Exchange, trace: TextIO | None = None,
                 *, engine: EngineModel | None = None,
                 set_throttle: Callable[[float], None] | None = None,
                 set_idle_bypass: Callable[[float], None] | None = None,
                 observe: Callable[[StepSignals], None] | None = None,
                 timed_ecu: Controller | None = None):
        if scenario.rev_demo and set_throttle is None:
            raise ValueError("rev demo requires a plant with throttle control")
        if scenario.idle_control and (set_throttle is None or set_idle_bypass is None):
            raise ValueError("idle control requires throttle and idle bypass actuators")
        self.engine = engine if engine is not None else Engine(scenario.initial_angle)
        if timed_ecu is not None and not isinstance(self.engine, NativeEngine):
            raise ValueError("the timed ECU requires the native plant")
        self.event_loop = (EventLoop(self.engine, timed_ecu, cam=scenario.cam)
                           if isinstance(self.engine, NativeEngine) and timed_ecu is not None else None)
        if scenario.air_source not in (None, AirSource.MAP):
            raise ValueError("MAF needs a physical sensor driver and transient intake observer")
        if scenario.air_source is not None and not hasattr(self.engine, "state"):
            raise ValueError("air sensors require the native gas model")
        self.air_sensor = MapSensorModel() if scenario.air_source == AirSource.MAP else None
        self.scenario, self.exchange, self.observe = scenario, exchange, observe
        self.set_throttle = set_throttle
        self.set_idle_bypass = set_idle_bypass
        self.throttle: float | None = None
        self.idle_bypass: float | None = None
        self.writer = csv.writer(trace, lineterminator="\n") if trace is not None else None
        if self.writer is not None:
            columns = ("t_us", "phase_deg", "rpm", "ckp", "sync", "ecu_deg", "ecu_rpm",
                                  "coils", "inj_cmd", "inj_applied", "burn", "starter", "load_nm",
                                  "ignition_on", "pump_on", "rail_pressure_kpa")
            if scenario.cam:
                columns += ("cam", "phase_sync", "ecu_phase_deg")
            if scenario.rev_demo or scenario.air_source is not None:
                columns += ("map_kpa", "throttle", "crank_net_nm",
                            "spark_lambda_1", "spark_lambda_2", "spark_lambda_3", "spark_lambda_4")
            if scenario.air_source is not None:
                columns += ("injector_requested_us", "injector_scheduled_us", "injection_limited")
                columns += ("air_source", "load_adc", "map_voltage_v", "map_sensor_kpa",
                            "iat_adc", "iat_c", "tps_adc", "tps_sensor", "air_charge_mg",
                            "cycle_fuel_mg", "target_lambda", "sensor_fault", "manifold_kelvin",
                            "overrun_cut", "air_input_fault", "transient_fuel_mg")
            if scenario.idle_control:
                columns += ("idle_bypass", "idle_target_rpm")
            if isinstance(self.engine, NativeEngine):
                columns += ("collector_lambda", "wideband_lambda")
            self.writer.writerow(columns)
        self.first_sync_us: int | None = None
        self.first_phase_sync_us: int | None = None
        self.rpm_at_release: float | None = None
        self.rpm_at_cut: float | None = None
        self.burns = [0] * 4
        self.unassisted_burns = 0
        self.status = Status(False, 0, 0)
        self.rail_pressure_kpa = 0.0
        self.prime_started_us: int | None = None
        self.prime_pressure_reached_us: int | None = None
        self.prime_complete = False
        self.pump_run_latched = False
        self.pump_low_rpm_since_us: int | None = None
        self._ignition_was_on = False

    @property
    def remaining(self) -> int:
        return (self.scenario.duration_ms * 1000 - self.engine.time_us) // STEP_US

    def step(self, inputs: DriverInputs | None = None) -> None:
        if self.remaining <= 0:
            raise ValueError("experiment complete")
        e, s = self.engine, self.scenario
        t, angle, rpm, ckp = e.time_us, e.angle % 720, e.rpm, e.ckp
        if inputs is None:
            inputs = DriverInputs(
                ignition_on=s.ignition_off_ms is None or t < s.ignition_off_ms * 1000,
                starter=s.starter_delay_ms * 1000 <= t < (s.starter_delay_ms + s.starter_ms) * 1000,
                fuel=t < s.fuel_cut_ms * 1000,
                load_nm=3.0 + (s.load_step_nm if 2_100_000 <= t < 2_700_000 else 0.0),
                throttle=0.0 if s.idle_control else 0.018,
            )
        ignition_on = inputs.ignition_on
        starter = inputs.starter and ignition_on
        fuel = inputs.fuel and ignition_on
        # No integration before a matching response. No phase/RPM on the wire.
        cam = e.cam if s.cam else None
        opening = self.throttle
        if s.rev_demo and t % revs.THROTTLE_UPDATE_US == 0:
            opening = revs.throttle_at(t, s.quick_throttle)
        if self.air_sensor is not None and not s.rev_demo:
            opening = inputs.throttle
        manifold_kpa = e.state.manifold_kpa if s.rev_demo or self.air_sensor is not None else None
        manifold_kelvin = e.state.manifold_kelvin if self.air_sensor is not None else None
        exhaust = ((e.collector_lambda, e.wideband_lambda)
                   if self.writer is not None and isinstance(e, NativeEngine) else ())
        raw_air = None
        if self.air_sensor is not None:
            raw_air = self.air_sensor.sample(t, manifold_kpa, manifold_kelvin, opening)
        if self.event_loop is None:
            if raw_air is not None:
                idle_input = {"idle_enabled": fuel} if s.idle_control else {}
                cmd, self.status = self.exchange(t, ckp, cam, sensors=raw_air, **idle_input)
            else:
                cmd, self.status = self.exchange(t, ckp, cam) if s.cam else self.exchange(t, ckp)
        if opening != self.throttle:
            assert self.set_throttle is not None
            self.set_throttle(opening)
            self.throttle = opening
        if self.event_loop is None and s.idle_control and self.status.idle_bypass != self.idle_bypass:
            assert self.set_idle_bypass is not None and self.status.idle_bypass is not None
            self.set_idle_bypass(self.status.idle_bypass)
            self.idle_bypass = self.status.idle_bypass
        if ignition_on and not self._ignition_was_on:
            self.prime_started_us = self.prime_pressure_reached_us = None
            self.prime_complete = False
        self._ignition_was_on = ignition_on
        # Prime ends after pressure reaches its threshold and a short hold,
        # bounded by a timeout. Cranking/running keeps the pump energized.
        turning = starter or rpm >= PUMP_RUNNING_RPM
        if not ignition_on:
            pump = False
            self.prime_complete = True
            self.pump_run_latched = False
            self.pump_low_rpm_since_us = None
        elif turning:
            pump = True
            self.prime_complete = True
            self.pump_run_latched = True
            self.pump_low_rpm_since_us = None
        elif self.pump_run_latched:
            if self.pump_low_rpm_since_us is None:
                self.pump_low_rpm_since_us = t
            if t - self.pump_low_rpm_since_us >= PUMP_STOP_DELAY_US:
                self.pump_run_latched = False
                self.pump_low_rpm_since_us = None
            pump = self.pump_run_latched
        else:
            if self.prime_started_us is None:
                self.prime_started_us = t
            if self.rail_pressure_kpa >= PUMP_TARGET_KPA * PUMP_PRIME_THRESHOLD:
                if self.prime_pressure_reached_us is None:
                    self.prime_pressure_reached_us = t
            hold_elapsed = (self.prime_pressure_reached_us is not None and
                            t - self.prime_pressure_reached_us >= PUMP_PRIME_HOLD_US)
            timeout = t - self.prime_started_us >= PUMP_PRIME_TIMEOUT_US
            if hold_elapsed or timeout:
                self.prime_complete = True
            pump = not self.prime_complete
        pressure_target = PUMP_TARGET_KPA if pump else 0.0
        tau_s = RAIL_PRESSURE_RISE_TAU_S if pump else RAIL_PRESSURE_DECAY_TAU_S
        self.rail_pressure_kpa += (pressure_target - self.rail_pressure_kpa) * min(
            1.0, STEP_US / 1_000_000 / tau_s)
        load = inputs.load_nm
        edges: tuple[SignalEdge, ...] | None = None
        if self.event_loop is not None:
            cmd, pins, self.status, burn, edges = self.event_loop.step(
                raw_air, starter=starter, load_nm=load, ignition=ignition_on, fuel=fuel,
                idle=s.idle_control)
        else:
            pins = Outputs(cmd.coils if ignition_on else 0, cmd.injectors if fuel else 0)
            burn = e.advance(pins, starter, load, ignition_on=ignition_on)
        if self.status.phase_d10 is not None and self.first_phase_sync_us is None:
            self.first_phase_sync_us = t
        if self.status.synced and self.first_sync_us is None:
            self.first_sync_us = t
        if t == (s.starter_delay_ms + s.starter_ms) * 1000:
            self.rpm_at_release = rpm
        if t == s.fuel_cut_ms * 1000:
            self.rpm_at_cut = rpm
        if burn:
            for i in range(4):
                self.burns[i] += (burn >> i) & 1
            if not starter and fuel:
                self.unassisted_burns += burn.bit_count()
        if self.writer is not None:
            row = (t, f"{angle:.5f}", f"{rpm:.5f}", int(ckp), int(self.status.synced),
                                  self.status.crank_d10 / 10, self.status.rpm, pins.coils, cmd.injectors,
                                  pins.injectors, burn, int(starter), load, int(ignition_on), int(pump),
                                  f"{self.rail_pressure_kpa:.2f}")
            if cam is not None:
                phase = self.status.phase_d10
                row += (int(cam), int(phase is not None), "" if phase is None else phase / 10)
            if s.rev_demo or self.air_sensor is not None:
                row += (manifold_kpa, opening, *e.combustion_diagnostics())
            if raw_air is not None:
                measured = decode_air_sample(raw_air)
                row += (self.status.injector_requested_us, self.status.injector_scheduled_us,
                        int(self.status.injection_limited))
                row += (raw_air.source.name.lower(), raw_air.load_adc, adc_voltage(raw_air.load_adc),
                        measured.manifold_kpa, raw_air.iat_adc, measured.temperature_k - 273.15,
                        raw_air.tps_adc, measured.throttle, self.status.air_charge_mg,
                        self.status.cycle_fuel_mg, self.status.target_lambda,
                        int(self.status.sensor_fault), manifold_kelvin, int(self.status.overrun_cut),
                        measured.fault, self.status.transient_fuel_mg)
            if s.idle_control:
                row += (self.status.idle_bypass, self.status.idle_target_rpm)
            self.writer.writerow(row + exhaust)
        if self.observe is not None:
            if not ignition_on:
                mode = "IGNITION_OFF" if e.rpm >= 50 else "OFF"
            elif starter:
                mode = "STARTING"
            elif e.rpm >= 500:
                mode = "RUNNING"
            else:
                mode = "IGNITION_ON"
            self.observe(StepSignals(pins, self.status, burn, starter, load, self.throttle,
                                     ignition_on, pump, self.rail_pressure_kpa, mode, cam, ckp, raw_air, edges))

    def summary(self) -> dict:
        summary = dict(profile=NAME, t_us=self.engine.time_us, first_sync_us=self.first_sync_us,
                    rpm_starter_off=self.rpm_at_release, rpm_fuel_cut=self.rpm_at_cut,
                    burns_by_cylinder=self.burns.copy(), unassisted_burns=self.unassisted_burns,
                    final_rpm=self.engine.rpm, final_sync=self.status.synced)
        if self.scenario.cam:
            summary.update(first_phase_sync_us=self.first_phase_sync_us,
                           final_phase_sync=self.status.phase_d10 is not None)
        if self.scenario.air_source is not None:
            summary.update(air_source=self.scenario.air_source.name.lower(),
                           final_sensor_fault=self.status.sensor_fault)
        return summary


def advance(run: Experiment, count: int, speed: float,
            paused: Callable[[], bool] = lambda: False) -> None:
    """Pacing is outside physics. Zero means unpaced, not zero simulated RPM."""
    if not math.isfinite(speed) or speed < 0 or count < 0:
        raise ValueError("speed and step count must be finite and nonnegative")
    start_us, wall = run.engine.time_us, time.monotonic()
    for _ in range(min(count, run.remaining)):
        if paused():
            break
        run.step()
        if speed:
            target = wall + (run.engine.time_us - start_us) / 1e6 * 100 / speed
            delay = target - time.monotonic()
            if delay > 0:
                time.sleep(delay)
