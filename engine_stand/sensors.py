"""Physical air sensors -> analogue voltage -> ADC codes; no ECU plant access.

Calibration is shared configuration, never a live pressure/temperature shortcut.
The MAP curve below is a documented GM 1-bar bench calibration, not a claimed
measurement of the particular Lacetti donor sensor. See README calibration notes.
"""
from dataclasses import dataclass
from enum import IntEnum
import math


class AirSource(IntEnum):
    MAP = 1
    MAF = 2


ADC_MAX = 4095
ADC_REFERENCE_V = 5.0


@dataclass(frozen=True)
class RawAirSample:
    source: AirSource
    load_adc: int
    iat_adc: int
    tps_adc: int

    def __post_init__(self):
        if not isinstance(self.source, AirSource):
            raise ValueError("unknown air sensor source")
        if any(type(x) is not int or not 0 <= x <= ADC_MAX
               for x in (self.load_adc, self.iat_adc, self.tps_adc)):
            raise ValueError("ADC code must be a 12-bit unsigned integer")


@dataclass(frozen=True)
class LinearCalibration:
    low_value: float
    low_v: float
    high_value: float
    high_v: float

    def __post_init__(self):
        if (not all(math.isfinite(x) for x in (self.low_value, self.low_v,
                                               self.high_value, self.high_v))
                or self.high_value <= self.low_value or not 0 <= self.low_v < self.high_v <= 5):
            raise ValueError("calibration requires increasing finite values and voltages")

    def voltage(self, value: float) -> float:
        return self.low_v + ((value - self.low_value) * (self.high_v - self.low_v)
                             / (self.high_value - self.low_value))

    def value(self, voltage: float) -> float:
        return self.low_value + ((voltage - self.low_v) * (self.high_value - self.low_value)
                                 / (self.high_v - self.low_v))


# Performance Electronics AN100, GM 16137039: 19.8 kPa at .5 V, 95.3 at 4.5 V.
MAP_CALIBRATION = LinearCalibration(19.8, 0.5, 95.3, 4.5)
TPS_CALIBRATION = LinearCalibration(0.0, 0.5, 1.0, 4.5)


def adc_voltage(code: int) -> float:
    return code * ADC_REFERENCE_V / ADC_MAX


def adc_code(voltage: float) -> int:
    return round(min(ADC_REFERENCE_V, max(0.0, voltage)) * ADC_MAX / ADC_REFERENCE_V)


def iat_voltage(kelvin: float) -> float:
    # Configured bench IAT: NTC 10k at 25 C, B=3950 K, 10k pull-up to 5 V.
    resistance_ratio = math.exp(3950.0 * (1 / kelvin - 1 / 298.15))
    return ADC_REFERENCE_V * resistance_ratio / (1 + resistance_ratio)


def iat_kelvin(voltage: float) -> float:
    ratio = voltage / (ADC_REFERENCE_V - voltage)
    return 1 / (1 / 298.15 + math.log(ratio) / 3950.0)


class MapSensorModel:
    """A configurable 1 ms pressure response and ADC, driven only by the plant.

    IAT measures gas at the plenum sensor location. Its thermal response is
    modelled with a separate 0.2 s time constant. These are bench assumptions.
    """
    source = AirSource.MAP

    def __init__(self, *, map_tau_s: float = 0.001, iat_tau_s: float = 0.2,
                 calibration: LinearCalibration = MAP_CALIBRATION):
        if any(not math.isfinite(x) or x < 0 for x in (map_tau_s, iat_tau_s)):
            raise ValueError("sensor time constants must be finite and nonnegative")
        self.map_tau_s, self.iat_tau_s = map_tau_s, iat_tau_s
        self.calibration = calibration
        self.last_us: int | None = None
        self.pressure = self.temperature = 0.0

    def sample(self, t_us: int, pressure_kpa: float, temperature_k: float,
               throttle: float) -> RawAirSample:
        if (not all(math.isfinite(x) for x in (pressure_kpa, temperature_k, throttle))
                or pressure_kpa < 0 or temperature_k <= 0 or not 0 <= throttle <= 1):
            raise ValueError("invalid physical sensor input")
        if self.last_us is None:
            self.pressure, self.temperature = pressure_kpa, temperature_k
        else:
            if t_us < self.last_us:
                raise ValueError("sensor time must not run backwards")
            dt = (t_us - self.last_us) / 1e6
            for name, value, tau in (("pressure", pressure_kpa, self.map_tau_s),
                                     ("temperature", temperature_k, self.iat_tau_s)):
                alpha = -math.expm1(-dt / tau) if tau else 1.0
                setattr(self, name, getattr(self, name) + alpha * (value - getattr(self, name)))
        self.last_us = t_us
        return RawAirSample(self.source, adc_code(self.calibration.voltage(self.pressure)),
                            adc_code(iat_voltage(self.temperature)),
                            adc_code(TPS_CALIBRATION.voltage(throttle)))


class WidebandSensorModel:
    """Already heated probe and controller. Input is mixed collector gas."""

    # Bosch LT4 indicated range. The 80 ms time constant is a bench assumption.
    MIN_LAMBDA = 0.75
    MAX_LAMBDA = 10.12

    def __init__(self):
        self.value: float | None = None

    def advance(self, collector_lambda: float | None, dt_s: float) -> float | None:
        if collector_lambda is None:
            self.value = None
        else:
            target = min(self.MAX_LAMBDA, max(self.MIN_LAMBDA, collector_lambda))
            if self.value is None:
                self.value = target
            else:
                self.value += -math.expm1(-dt_s / 0.08) * (target - self.value)
        return self.value
