"""Slow control loop. Input: measured status. Output: one immutable command set."""
from dataclasses import dataclass, replace
import math

from .air_charge import LoadSample, SpeedDensity, FuelModel, AirChargeEstimator
from .sensors import AirSource

UPDATE_US = 10_000
VALID_US = 40_000
BASE_FUEL = FuelModel()
# Steady-state charge calibration for test-i4 after fixing flow enthalpy.
BENCH_AIR_CHARGE = SpeedDensity(volumetric_efficiency=1.0)
OVERRUN_ENTER_RPM = 2200
OVERRUN_EXIT_RPM = 1300
OVERRUN_CLOSED_TPS = 0.025
OVERRUN_OPEN_TPS = 0.035
DEFAULT_IDLE_RPM = 900
MIN_IDLE_RPM = 600


@dataclass(frozen=True)
class Status:
    synced: bool
    rpm: int
    crank_d10: int          # estimated mechanical angle in tenths of a degree
    phase_d10: int | None = None
    load: LoadSample | None = None
    injector_requested_us: int = 0
    injector_scheduled_us: int = 0
    injection_limited: bool = False
    air_charge_mg: float = 0.0
    cycle_fuel_mg: float = 0.0
    target_lambda: float = 0.0
    sensor_fault: bool = False
    overrun_cut: bool = False
    idle_bypass: float | None = None
    idle_target_rpm: int | None = None
    transient_fuel_mg: float = 0.0
    precise_crank_deg: float | None = None

    @property
    def crank_deg(self) -> float:
        return self.crank_d10 / 10 if self.precise_crank_deg is None else self.precise_crank_deg

    @property
    def cycle_position(self) -> tuple[float, int]:
        if self.phase_d10 is None:
            return self.crank_deg, 360
        return self.crank_deg + (self.phase_d10 - self.crank_d10) / 10, 720


@dataclass(frozen=True)
class Setpoints:
    advance_deg: float
    dwell_us: int
    injector_us: int        # per cylinder per crank revolution; two doses per 720°
    valid_until_us: int     # exclusive, engine's virtual clock
    air_charge_mg: float = 0.0
    cycle_fuel_mg: float = 0.0
    target_lambda: float = 0.0
    sensor_fault: bool = False
    sequential_injection_deg: float = 270  # start of pulse, degrees before compression TDC
    transient_fuel_mg: float = 0.0
    paired_injection_deg: float = 90  # start of pulse, degrees before either TDC


def overrun_cut(status: Status, active: bool) -> bool:
    """Fuel cut for the warm bench profile, using decoded speed and valid TPS."""
    load = status.load
    if not status.synced or load is None or not load.throttle_valid:
        return False
    if active:
        return status.rpm > OVERRUN_EXIT_RPM and load.throttle < OVERRUN_OPEN_TPS
    return status.rpm >= OVERRUN_ENTER_RPM and load.throttle <= OVERRUN_CLOSED_TPS


class TransientFuel:
    """Optional test-i4 enrichment estimated from MAP rise during pedal opening."""

    MIN_TPS_RATE = 0.4  # fraction per second
    MIN_MAP_RATE = 40.0  # kPa per second
    MAP_FILTER_S = 0.020
    PRESSURE_LOOKAHEAD_S = 0.025
    MIN_ADDITION = 0.001  # end the decay below 0.1% of the base dose
    BASE_TARGET_WITHOUT_ADDITION = 0.90

    def __init__(self, *, max_fraction: float, decay_s: float):
        if not (math.isfinite(max_fraction) and 0 < max_fraction <= 1
                and math.isfinite(decay_s) and decay_s > 0):
            raise ValueError("transient fuel requires a fraction in (0, 1] and a positive decay")
        self.max_fraction = max_fraction
        self.decay_s = decay_s
        self.previous: tuple[int, float, float] | None = None
        self.map_rate = 0.0
        self.fraction = 0.0

    def apply(self, t_us: int, status: Status, command: Setpoints) -> Setpoints:
        load = status.load
        if (not status.synced or status.rpm < 450 or command.sensor_fault
                or command.cycle_fuel_mg <= 0 or load is None or load.fault
                or not load.throttle_valid or load.source != AirSource.MAP
                or load.manifold_kpa is None or load.manifold_kpa <= 0):
            self.previous = None
            self.map_rate = self.fraction = 0.0
            return command

        pressure = load.manifold_kpa
        previous = self.previous
        self.previous = (t_us, pressure, load.throttle)
        if previous is None or not 0 < t_us - previous[0] <= VALID_US:
            self.map_rate = self.fraction = 0.0
            return command

        then, previous_pressure, previous_tps = previous
        dt_s = (t_us - then) / 1e6
        tps_change = load.throttle - previous_tps
        if tps_change < 0:
            self.map_rate = self.fraction = 0.0
            return command

        rate = (pressure - previous_pressure) / dt_s
        self.map_rate += -math.expm1(-dt_s / self.MAP_FILTER_S) * (rate - self.map_rate)
        self.fraction *= math.exp(-dt_s / self.decay_s)
        if tps_change / dt_s >= self.MIN_TPS_RATE:
            rise = max(0.0, self.map_rate - self.MIN_MAP_RATE)
            estimated = min(self.max_fraction, self.PRESSURE_LOOKAHEAD_S * rise / pressure)
            self.fraction = max(self.fraction, estimated)
        if self.fraction < self.MIN_ADDITION:
            self.fraction = 0.0
            return command

        # The bench calibration already enriches the base dose at high MAP.
        blend = ((command.target_lambda - self.BASE_TARGET_WITHOUT_ADDITION)
                 / (1.0 - self.BASE_TARGET_WITHOUT_ADDITION))
        applied = self.fraction * min(1.0, max(0.0, blend))
        if applied < self.MIN_ADDITION:
            return command
        additional = command.cycle_fuel_mg * applied
        return replace(command, cycle_fuel_mg=command.cycle_fuel_mg + additional,
                       injector_us=round(command.injector_us * (1 + applied)),
                       transient_fuel_mg=additional)


class IdleControl:
    """Test-i4 bypass calibration using speed from the crank decoder."""

    BASE_OPENING = 0.26
    CRANK_OPENING = 0.40
    KP = 0.0007
    KI = 0.00055
    FILTER_TAU_S = 0.10

    def __init__(self, target_rpm: int = DEFAULT_IDLE_RPM):
        if type(target_rpm) is not int or not MIN_IDLE_RPM <= target_rpm < OVERRUN_EXIT_RPM:
            raise ValueError("idle target must be an integer from 600 to 1299 rpm")
        self.target_rpm = target_rpm
        self.filtered_rpm: float | None = None
        self.integral = 0.0
        self.opening = 0.0

    def update(self, status: Status, *, enabled: bool, cut: bool) -> None:
        load = status.load
        if (not enabled or cut or load is None or not load.throttle_valid
                or load.throttle > OVERRUN_CLOSED_TPS):
            self.filtered_rpm = None
            self.integral = 0.0
            self.opening = 0.0
            return
        if not status.synced or status.rpm < 450:
            self.filtered_rpm = None
            self.integral = 0.0
            self.opening = self.CRANK_OPENING
            return
        dt_s = UPDATE_US / 1e6
        if self.filtered_rpm is None:
            self.filtered_rpm = status.rpm
        self.filtered_rpm += dt_s / (self.FILTER_TAU_S + dt_s) * (status.rpm - self.filtered_rpm)
        error = self.target_rpm - self.filtered_rpm
        proportional = self.BASE_OPENING + self.KP * error
        requested = proportional + self.integral
        if (requested < 1 and error > 0) or (requested > 0 and error < 0):
            self.integral += self.KI * error * dt_s
        self.opening = min(1.0, max(0.0, proportional + self.integral))


def calculate(t_us: int, status: Status, *, estimator: AirChargeEstimator = BENCH_AIR_CHARGE,
              fuel: FuelModel | None = None) -> Setpoints:
    if status.load is not None:
        load = status.load
        fault = bool(load.fault) or load.source != estimator.source
        air = estimator.estimate_mg(status.rpm, load) if not fault else 0.0
        # Bench calibration for test-i4. Use absolute manifold pressure as
        # the load signal, with a continuous transition from light load.
        has_map = not fault and load.manifold_kpa is not None
        high_load = (min(1.0, max(0.0, (load.manifold_kpa - 45) / 30))
                     if has_map and status.rpm >= 450 else 0.0)
        if fuel is None:
            fuel = FuelModel(target_lambda=1.0 - 0.15 * high_load) if high_load else BASE_FUEL
        dose = fuel.fuel_mg(air)
        blend = min(1.0, max(0.0, (status.rpm - 450) / 850))
        running_advance = 10 + 7 * blend
        speed = min(1.0, max(0.0, (status.rpm - 1300) / 1700))
        running_advance += high_load * (10 + 9 * speed)
        # Start injection near the intake stroke.
        return Setpoints(8.0 if status.rpm < 450 else running_advance,
                         2500 if status.rpm < 450 else 2000,
                         fuel.revolution_pulse_us(dose), t_us + VALID_US,
                         air, dose, fuel.target_lambda, fault,
                         sequential_injection_deg=360)
    if status.rpm < 450:
        return Setpoints(8.0, 2500, 2600, t_us + VALID_US)
    blend = min(1.0, (status.rpm - 450) / 850)
    return Setpoints(10 + 7 * blend, 2000, round(2400 - 1200 * blend), t_us + VALID_US)
