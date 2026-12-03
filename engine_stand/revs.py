"""Throttle and fuel calibration for the synthetic revs demonstration."""
from dataclasses import replace

from .strategy import Setpoints, Status, calculate

DURATION_MS = 25_000
FUEL_CUT_MS = 22_000
THROTTLE_UPDATE_US = 10_000

# Seconds and throttle positions. RPM is a result of the simulation.
THROTTLE = (
    (0, 0.018), (6, 0.018), (8, 0.061), (12, 0.061),
    (14, 0.137), (19, 0.137), (20, 0.018),
)


def throttle_at(t_us: int, quick: bool = False) -> float:
    t = t_us / 1_000_000
    for (start, low), (end, high) in zip(THROTTLE, THROTTLE[1:]):
        if t < end:
            ramp = 0.5 if quick and high > low else end - start
            return low + (high - low) * min(1.0, (t - start) / ramp)
    return THROTTLE[-1][1]


def calculate_setpoints(t_us: int, status: Status) -> Setpoints:
    base = calculate(t_us, status)
    enrichment = min(1.0, max(0.0, (status.rpm - 1550) / 1200))
    dose = base.injector_us * (1 + enrichment)
    if status.load is not None and status.rpm >= 450:
        # Reference load along the original steady points of this stand.
        blend = min(1.0, max(0.0, (status.rpm - 1500) / 2100))
        reference_kpa = 21 + 17 * blend
        reference_throttle = 0.018 + 0.119 * blend
        pressure_ratio = status.load.manifold_kpa / reference_kpa
        throttle_error = status.load.throttle - reference_throttle
        correction = pressure_ratio + 0.8 * throttle_error
        dose *= min(1.8, max(0.65, correction))
    return replace(base, injector_us=round(dose))
