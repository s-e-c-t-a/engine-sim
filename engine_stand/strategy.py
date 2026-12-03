"""Slow control loop. Input: measured status. Output: one immutable command set."""
from dataclasses import dataclass

UPDATE_US = 10_000
VALID_US = 40_000


@dataclass(frozen=True)
class LoadSample:
    manifold_kpa: float
    throttle: float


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


@dataclass(frozen=True)
class Setpoints:
    advance_deg: float
    dwell_us: int
    injector_us: int        # per cylinder per crank revolution; two doses per 720°
    valid_until_us: int     # exclusive, engine's virtual clock


def calculate(t_us: int, status: Status) -> Setpoints:
    # Illustrative cranking and running curves for test-i4, NOT an ECU map.
    if status.rpm < 450:
        return Setpoints(8.0, 2500, 2600, t_us + VALID_US)
    blend = min(1.0, (status.rpm - 450) / 850)
    return Setpoints(10 + 7 * blend, 2000, round(2400 - 1200 * blend), t_us + VALID_US)
