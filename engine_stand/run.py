"""Engine-side experiment and diagnostic trace. Neither is part of the ECU."""
from collections.abc import Callable
import csv
from dataclasses import dataclass
import math
import time
from typing import Protocol, TextIO

from .plant import Engine
from .profile import NAME, Outputs, STEP_US
from .strategy import Status

Exchange = Callable[[int, bool], tuple[Outputs, Status]]


class EngineModel(Protocol):
    @property
    def time_us(self) -> int: ...
    @property
    def angle(self) -> float: ...
    @property
    def rpm(self) -> float: ...
    @property
    def ckp(self) -> bool: ...

    def advance(self, pins: Outputs, starter: bool, load_nm: float) -> int: ...


@dataclass(frozen=True)
class StepSignals:
    pins: Outputs
    status: Status
    burn: int
    starter: bool
    load_nm: float


@dataclass(frozen=True)
class Scenario:
    duration_ms: int = 5000
    starter_ms: int = 1500
    fuel_cut_ms: int = 3000
    initial_angle: float = 0
    load_step_nm: float = 4.0

    def __post_init__(self):
        if self.duration_ms <= 0 or self.starter_ms < 0 or self.fuel_cut_ms < 0:
            raise ValueError("duration must be positive; switch times must be nonnegative")
        if not 0 <= self.initial_angle < 720:
            raise ValueError("initial angle must be in [0, 720) degrees")
        if not math.isfinite(self.load_step_nm) or self.load_step_nm < 0:
            raise ValueError("load step must be finite and nonnegative")


class Experiment:
    def __init__(self, scenario: Scenario, exchange: Exchange, trace: TextIO | None = None,
                 *, engine: EngineModel | None = None,
                 observe: Callable[[StepSignals], None] | None = None):
        self.engine = engine if engine is not None else Engine(scenario.initial_angle)
        self.scenario, self.exchange, self.observe = scenario, exchange, observe
        self.writer = csv.writer(trace, lineterminator="\n") if trace is not None else None
        if self.writer is not None:
            self.writer.writerow(("t_us", "phase_deg", "rpm", "ckp", "sync", "ecu_deg", "ecu_rpm",
                                  "coils", "inj_cmd", "inj_applied", "burn", "starter", "load_nm"))
        self.first_sync_us: int | None = None
        self.rpm_at_release: float | None = None
        self.rpm_at_cut: float | None = None
        self.burns = [0] * 4
        self.unassisted_burns = 0
        self.status = Status(False, 0, 0)

    @property
    def remaining(self) -> int:
        return (self.scenario.duration_ms * 1000 - self.engine.time_us) // STEP_US

    def step(self) -> None:
        if self.remaining <= 0:
            raise ValueError("experiment complete")
        e, s = self.engine, self.scenario
        t, angle, rpm, ckp = e.time_us, e.angle % 720, e.rpm, e.ckp
        # No integration before a matching response. No phase/RPM on the wire.
        cmd, self.status = self.exchange(t, ckp)
        starter = t < s.starter_ms * 1000
        fuel = t < s.fuel_cut_ms * 1000
        load = 3.0 + (s.load_step_nm if 2_100_000 <= t < 2_700_000 else 0.0)
        pins = Outputs(cmd.coils, cmd.injectors if fuel else 0)
        burn = e.advance(pins, starter, load)
        if self.status.synced and self.first_sync_us is None:
            self.first_sync_us = t
        if t == s.starter_ms * 1000:
            self.rpm_at_release = rpm
        if t == s.fuel_cut_ms * 1000:
            self.rpm_at_cut = rpm
        if burn:
            for i in range(4):
                self.burns[i] += (burn >> i) & 1
            if not starter and fuel:
                self.unassisted_burns += burn.bit_count()
        if self.writer is not None:
            self.writer.writerow((t, f"{angle:.5f}", f"{rpm:.5f}", int(ckp), int(self.status.synced),
                                  self.status.crank_d10 / 10, self.status.rpm, pins.coils, cmd.injectors,
                                  pins.injectors, burn, int(starter), load))
        if self.observe is not None:
            self.observe(StepSignals(pins, self.status, burn, starter, load))

    def summary(self) -> dict:
        return dict(profile=NAME, t_us=self.engine.time_us, first_sync_us=self.first_sync_us,
                    rpm_starter_off=self.rpm_at_release, rpm_fuel_cut=self.rpm_at_cut,
                    burns_by_cylinder=self.burns.copy(), unassisted_burns=self.unassisted_burns,
                    final_rpm=self.engine.rpm, final_sync=self.status.synced)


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
