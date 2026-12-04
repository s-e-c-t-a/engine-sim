"""Slow control loop. Input: measured status. Output: one immutable command set."""
from dataclasses import dataclass

from .air_charge import LoadSample, SpeedDensity, FuelModel, AirChargeEstimator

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
    spark_reference_deg: int = 42  # tooth used to schedule dwell and spark, degrees BTDC
    sequential_injection_deg: int = 270  # start of pulse, degrees before compression TDC


def overrun_cut(status: Status, active: bool) -> bool:
    """Fuel cut for the warm bench profile, using decoded speed and valid TPS."""
    load = status.load
    if not status.synced or load is None or not load.throttle_valid:
        return False
    if active:
        return status.rpm > OVERRUN_EXIT_RPM and load.throttle < OVERRUN_OPEN_TPS
    return status.rpm >= OVERRUN_ENTER_RPM and load.throttle <= OVERRUN_CLOSED_TPS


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
        # Start injection near the intake stroke. Schedule the coil from an
        # earlier tooth so raising the advance does not truncate its dwell.
        return Setpoints(8.0 if status.rpm < 450 else running_advance,
                         2500 if status.rpm < 450 else 2000,
                         fuel.revolution_pulse_us(dose), t_us + VALID_US,
                         air, dose, fuel.target_lambda, fault,
                         spark_reference_deg=90,
                         sequential_injection_deg=360)
    if status.rpm < 450:
        return Setpoints(8.0, 2500, 2600, t_us + VALID_US)
    blend = min(1.0, (status.rpm - 450) / 850)
    return Setpoints(10 + 7 * blend, 2000, round(2400 - 1200 * blend), t_us + VALID_US)
