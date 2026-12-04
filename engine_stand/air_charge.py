"""ECU air-charge estimators. Inputs are sensor readings, never plant state.

Each estimator returns fresh-air mass per cylinder per 720-degree cycle. Fuel
calculation and pin scheduling do not depend on the selected sensor technology.
"""
from dataclasses import dataclass
import math
from typing import Protocol

from .sensors import (AirSource, RawAirSample, MAP_CALIBRATION, TPS_CALIBRATION,
                      LinearCalibration, TabulatedCalibration, adc_voltage, iat_kelvin)


@dataclass(frozen=True)
class LoadSample:
    manifold_kpa: float | None
    throttle: float
    temperature_k: float = 298.15
    source: AirSource = AirSource.MAP
    mass_flow_g_s: float | None = None
    fault: str = ""
    sample_us: int = 0
    throttle_valid: bool = True


def decode_air_sample(
    raw: RawAirSample, *, t_us: int = 0,
    calibration: LinearCalibration | TabulatedCalibration = MAP_CALIBRATION,
) -> LoadSample:
    load_v, iat_v, tps_v = map(adc_voltage, (raw.load_adc, raw.iat_adc, raw.tps_adc))
    load_low = load_v <= 0.1
    load_high = load_v >= 4.95  # Keep the 4.9 V MAP endpoint inside the usable band.
    tps_valid = 0.1 < tps_v < 4.9
    if raw.source != AirSource.MAP:
        fault = "unsupported_air_sensor"
    elif load_low:
        fault = "load_circuit_low"
    elif load_high:
        fault = "load_circuit_high"
    elif not 0.1 < iat_v < 4.9:
        fault = "iat_circuit"
    elif not tps_valid:
        fault = "tps_circuit"
    else:
        fault = ""
    temperature = iat_kelvin(iat_v) if 0 < iat_v < 5 else 298.15
    pressure = (calibration.value(load_v)
                if raw.source == AirSource.MAP and not (load_low or load_high) else None)
    if not fault and (pressure is None or pressure <= 0 or not 150 < temperature < 500):
        fault = "air_sensor_range"
    return LoadSample(pressure, min(1.0, max(0.0, TPS_CALIBRATION.value(tps_v))),
                      temperature, raw.source, fault=fault, sample_us=t_us,
                      throttle_valid=tps_valid)


class AirChargeEstimator(Protocol):
    @property
    def source(self) -> AirSource: ...

    def estimate_mg(self, rpm: float, sample: LoadSample) -> float: ...


@dataclass(frozen=True)
class SpeedDensity:
    # Current synthetic geometry: 82 mm bore, 75.6 mm stroke, four cylinders.
    # VE is a physical calibration parameter, independent of target mixture.
    cylinder_m3: float = math.pi / 4 * 0.082 ** 2 * 0.0756
    volumetric_efficiency: float = 0.9
    gas_constant: float = 287.05  # J/(kg K), dry air
    source: AirSource = AirSource.MAP

    def __post_init__(self):
        if any(not math.isfinite(x) or x <= 0 for x in
               (self.cylinder_m3, self.volumetric_efficiency, self.gas_constant)):
            raise ValueError("speed-density calibration must be finite and positive")

    def estimate_mg(self, rpm: float, sample: LoadSample) -> float:
        if sample.source != self.source or sample.manifold_kpa is None:
            raise ValueError("speed density requires a MAP sensor")
        return (sample.manifold_kpa * 1000 * self.cylinder_m3 * self.volumetric_efficiency
                / (self.gas_constant * sample.temperature_k) * 1e6)


@dataclass(frozen=True)
class SteadyMaf:
    """Steady-state MAF estimator for a future driver, not a transient observer.

    A real MAF provider must additionally account for intake storage/delay during
    transients. No simulated MAF hardware or transfer curve is claimed here.
    """
    cylinders: int = 4
    source: AirSource = AirSource.MAF

    def estimate_mg(self, rpm: float, sample: LoadSample) -> float:
        if sample.source != self.source or sample.mass_flow_g_s is None:
            raise ValueError("MAF requires a calibrated mass-flow sensor")
        return sample.mass_flow_g_s * 1000 * 120 / (self.cylinders * rpm) if rpm > 0 else 0.0


@dataclass(frozen=True)
class FuelModel:
    # Iso-octane surrogate used by the native plant (not pump-gasoline tuning).
    stoich_afr: float = (12.5 / 0.21 * (0.79 * 28 + 0.21 * 32) / 114.23)
    injector_mg_per_ms: float = 3.2
    target_lambda: float = 1.0

    def __post_init__(self):
        if any(not math.isfinite(x) or x <= 0 for x in
               (self.stoich_afr, self.injector_mg_per_ms, self.target_lambda)):
            raise ValueError("fuel calibration must be finite and positive")

    def fuel_mg(self, air_mg: float) -> float:
        return air_mg / (self.stoich_afr * self.target_lambda)

    def revolution_pulse_us(self, cycle_fuel_mg: float) -> int:
        # Setpoints use two equal doses per 720 degrees; Reflex combines them
        # for sequential injection. The native injector currently has no dead time.
        return round(cycle_fuel_mg / self.injector_mg_per_ms * 1000 / 2)
