"""Fast CKP decoder and independent pin timers, all in virtual microseconds."""
import math

from .profile import (COMPRESSION_TDC, ECU_CLOCK_HZ, MISSING, Outputs, PITCH, PRESENT,
                      SLOTS, STEP_US, ecu_ticks_per_us)
from .strategy import Setpoints, Status

def locked_status(slot: int, period_us: float, elapsed_us: float, *, precise: bool = False) -> Status:
    """Interpolate diagnostics between decoded teeth of the test wheel."""
    limit = MISSING + 1 if slot == PRESENT - 1 else 1
    fraction = min(elapsed_us / period_us, limit)
    angle = PITCH * (slot + fraction)
    return Status(True, round(60e6 / (SLOTS * period_us)), min(int(10 * angle), 3599),
                  precise_crank_deg=min(angle, math.nextafter(360.0, 0.0)) if precise else None)


class Decoder:
    def __init__(self, *, edge_slack_us: float = STEP_US):
        self.edge_slack_us = edge_slack_us
        self.level: bool | None = None
        self._lose_reference()

    def _lose_reference(self):
        self.last_rise: float | None = None
        self.period = 0.0
        self.slot: int | None = None
        self.synced = False
        self.normal_count = 0

    def observe(self, t: float, level: bool) -> int | None:
        """Return a tooth number ONLY on a locked rising edge."""
        if self.last_rise is not None:
            if t > self.last_rise + self.timeout_us:
                self._lose_reference()
        rising = self.level is False and level
        self.level = level
        if not rising:
            return None

        last, self.last_rise = self.last_rise, t
        if last is None:
            return None
        dt = t - last
        ratio = dt / self.period if self.period else 0
        if 0.55 < ratio < 1.55:
            self.period += 0.4 * (dt - self.period)
            self.normal_count += 1
            if self.slot == PRESENT - 1:          # expected gap did not arrive
                self.slot, self.synced = None, False
            elif self.slot is not None:
                self.slot += 1
        elif self.normal_count >= 4 and 2.3 < ratio < 3.8:
            # First plausible gap is a candidate. Lock only after one whole
            # correctly counted revolution; don't infer 720° cycle phase.
            self.synced = self.slot == PRESENT - 1
            self.slot = 0
            self.period = dt / (MISSING + 1)
            self.normal_count = 0
        else:
            self.slot, self.synced = None, False
            self.normal_count = 0
            self.period = dt
        return self.slot if self.synced else None

    def status(self, t: float, *, precise: bool = False) -> Status:
        if not self.synced or self.last_rise is None or self.slot is None:
            return Status(False, 0, 0)
        return locked_status(self.slot, self.period, t - self.last_rise, precise=precise)

    @property
    def limit_deg(self) -> float:
        if self.slot is None:
            return 0
        length = MISSING + 1 if self.slot == PRESENT - 1 else 1
        return PITCH * (self.slot + length)

    @property
    def timeout_us(self) -> float:
        return min(150_000, 4.5 * self.period + self.edge_slack_us) if self.period else 150_000


class InjectorTimer:
    """Reserve one start per cylinder cycle and hold the issued pulse width."""

    def __init__(self):
        self.clear()

    def clear(self):
        self.end_tick = 0
        self.last_start_d10: float | None = None
        self.last_start_generation = 0
        self.last_dose_revolutions = 1
        self.reset_phase()

    def reset_phase(self):
        self.pending: tuple[float, float] | None = None  # start position and associated TDC
        self.last_tdc_d10: float | None = None

    def due(self, position: float, phase: float, cycle: int, tdc: int,
            advance: int | None) -> float | None:
        if self.pending is None and advance is not None:
            start = position + (tdc - advance - phase) % cycle
            target_tdc = start + advance
            if self.last_tdc_d10 is not None and target_tdc <= self.last_tdc_d10 + 1e-8:
                # An angle update must not reserve a second event for the same TDC.
                skip = (self.last_tdc_d10 - target_tdc + 1e-8) // cycle + 1
                start += skip * cycle
                target_tdc += skip * cycle
            self.pending = (start, target_tdc)
        if self.pending is None or position + 1e-8 < self.pending[0]:
            return None
        start, self.last_tdc_d10 = self.pending
        self.pending = None
        return start


class CoilTimer:
    """Start by predicted dwell time. Fire at the tracked crank angle."""

    MAX_DWELL_US = 4000

    def __init__(self):
        self.started_us: float | None = None
        self.advance_deg = 0.0
        self.remaining_deg = 0.0
        self.previous_crank_deg = 0.0
        self.start_crank_deg = 0.0
        self.start_rpm = 0
        self.last_dwell_us = 0

    def drive(self, t: float, tdc: float, status: Status, cmd: Setpoints | None) -> bool:
        if not status.synced or status.rpm <= 0:
            self.started_us = None
            return False

        crank = status.crank_deg
        if self.started_us is not None:
            # Keep the full distance to the latched event, including any
            # preceding revolution. CKP updates continue even if CAM sync changes.
            self.remaining_deg -= math.remainder(crank - self.previous_crank_deg, 360)
            self.previous_crank_deg = crank
            dwell = t - self.started_us
            if self.remaining_deg <= 1e-9 or dwell >= self.MAX_DWELL_US:
                self.last_dwell_us = dwell
                self.started_us = None
                return False
            return True

        if cmd is None or t >= cmd.valid_until_us:
            return False
        angle, cycle = status.cycle_position
        distance = (tdc - cmd.advance_deg - angle) % cycle
        dwell = min(cmd.dwell_us, self.MAX_DWELL_US)
        delay_us = distance * 60_000_000 / (360 * status.rpm)
        if distance <= 1e-9 or delay_us > dwell + 1e-8:
            return False
        self.started_us = t
        self.advance_deg = cmd.advance_deg
        self.remaining_deg = distance
        self.previous_crank_deg = crank
        self.start_crank_deg = crank
        self.start_rpm = status.rpm
        return True


class Reflex:
    def __init__(self, decoder=None, *, injector_sample_us: int | None = None,
                 clock_hz: int = ECU_CLOCK_HZ):
        if injector_sample_us is not None and injector_sample_us <= 0:
            raise ValueError("injector sample interval must be positive")
        self.decoder = Decoder() if decoder is None else decoder
        self.clock_hz = clock_hz
        self.ticks_per_us = ecu_ticks_per_us(clock_hz)
        self.injector_sample_ticks = (injector_sample_us * self.ticks_per_us
                                      if injector_sample_us is not None else None)
        self.coils = [CoilTimer() for _ in COMPRESSION_TDC]
        self.injectors = [InjectorTimer() for _ in COMPRESSION_TDC]
        self.injection_position: float | None = None
        self.injection_crank: float | None = None
        self.injection_phase: tuple[int, int] | None = None
        self.injection_generation = 0
        self.injector_requested_us = 0
        self.injector_scheduled_us = 0
        self.injection_limited = False

    def drive(self, t: float, status: Status, cmd: Setpoints | None) -> Outputs:
        coils = sum(1 << cylinder for cylinder, (tdc, coil) in enumerate(zip(COMPRESSION_TDC, self.coils))
                    if coil.drive(t, tdc, status, cmd))
        return Outputs(coils, self.drive_injectors_at_tick(round(t * self.ticks_per_us), status, cmd))

    def drive_injectors_at_tick(self, tick: int, status: Status, cmd: Setpoints | None) -> int:
        """Drive injector pins on the ECU clock from a timestamped angle estimate."""
        self.injector_requested_us = 0
        self.injector_scheduled_us = 0
        self.injection_limited = False
        if not status.synced or status.rpm <= 0:
            for timer in self.injectors:
                timer.clear()
            self.injection_position = self.injection_crank = self.injection_phase = None
            return 0

        angle_deg, cycle_deg = status.cycle_position
        revolutions, angle, cycle = cycle_deg // 360, 10 * angle_deg, 10 * cycle_deg
        crank = 10 * status.crank_deg
        previous = self.injection_position
        previous_crank = self.injection_crank
        position = crank if previous is None or previous_crank is None else previous + (crank - previous_crank) % 3600
        self.injection_position = position
        self.injection_crank = crank
        phase_key = (cycle, round((position - angle) / 3600) % revolutions)
        if phase_key != self.injection_phase:
            self.injection_phase = phase_key
            self.injection_generation += 1
            for timer in self.injectors:
                timer.reset_phase()

        valid = cmd is not None and tick < cmd.valid_until_us * self.ticks_per_us
        advance = None
        if valid and cmd is not None:
            degrees = cmd.paired_injection_deg if revolutions == 1 else cmd.sequential_injection_deg
            advance = round(10 * (degrees % (360 * revolutions))) % cycle
        for tdc, timer in zip(COMPRESSION_TDC, self.injectors):
            event = timer.due(position, angle, cycle, 10 * tdc, advance)
            if event is None or not valid or cmd is None:
                continue
            requested = max(0, cmd.injector_us * revolutions)
            requested_ticks = requested * self.ticks_per_us
            interval_ticks = 60 * self.clock_hz * revolutions // status.rpm
            low_ticks = self.injector_sample_ticks or 1
            if self.injector_sample_ticks is not None:
                # The level-only stand transport needs a low observation between pulses.
                interval_ticks = interval_ticks // low_ticks * low_ticks
            width = min(requested_ticks, max(0, interval_ticks - low_ticks))
            self.injector_requested_us = requested
            self.injection_limited |= width < requested_ticks
            if width <= 0:
                continue
            if ((timer.end_tick and tick < timer.end_tick + low_ticks)
                    or (timer.last_start_generation != self.injection_generation
                        and timer.last_start_d10 is not None
                        and event - timer.last_start_d10 < 3600 * timer.last_dose_revolutions)):
                # Preserve the low sample and let the previous dose cover its interval.
                self.injection_limited = True
                continue
            timer.end_tick = tick + width
            timer.last_start_d10 = event
            timer.last_start_generation = self.injection_generation
            timer.last_dose_revolutions = revolutions
            self.injector_scheduled_us = width // self.ticks_per_us
        return sum(1 << cylinder for cylinder, timer in enumerate(self.injectors) if tick < timer.end_tick)

    def next_output_tick(self, tick: int, status: Status, cmd: Setpoints | None,
                         period_us: float, forward_deg: float, limit: int) -> int:
        """Find the next time or angular deadline before any change in CKP estimate."""
        if not status.synced or status.rpm <= 0 or period_us <= 0:
            return limit
        ticks_per_degree = period_us * self.ticks_per_us / PITCH

        def at_angle(distance: float) -> int:
            if 0 < distance <= forward_deg + 1e-9:
                return tick + max(1, math.ceil(distance * ticks_per_degree - 1e-8))
            return limit

        for injector in self.injectors:
            if injector.end_tick > tick:
                limit = min(limit, injector.end_tick)
            if injector.pending is not None and self.injection_position is not None:
                limit = min(limit, at_angle((injector.pending[0] - self.injection_position) / 10))
        angle, cycle = status.cycle_position
        rpm_deg_per_us = status.rpm * 360 / 60_000_000
        for tdc, coil in zip(COMPRESSION_TDC, self.coils):
            if coil.started_us is not None:
                expiry = round((coil.started_us + coil.MAX_DWELL_US) * self.ticks_per_us)
                limit = min(limit, at_angle(coil.remaining_deg), expiry)
            elif cmd is not None and tick < cmd.valid_until_us * self.ticks_per_us:
                distance = (tdc - cmd.advance_deg - angle) % cycle
                dwell = min(cmd.dwell_us, coil.MAX_DWELL_US)
                limit = min(limit, at_angle(distance - dwell * rpm_deg_per_us))
        return limit
