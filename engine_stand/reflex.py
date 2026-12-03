"""Fast CKP decoder and independent pin timers, all in virtual microseconds."""
from .cam_decoder import CamDecoder
from .profile import COMPRESSION_TDC, MISSING, Outputs, PITCH, PRESENT, SLOTS, STEP_US
from .strategy import Setpoints, Status


def locked_status(slot: int, period_us: float, elapsed_us: int) -> Status:
    """Interpolate diagnostics between decoded teeth of the test wheel."""
    limit = MISSING + 1 if slot == PRESENT - 1 else 1
    fraction = min(elapsed_us / period_us, limit)
    return Status(True, round(60e6 / (SLOTS * period_us)),
                  min(int(10 * PITCH * (slot + fraction)), 3599))


class Decoder:
    def __init__(self):
        self.level: bool | None = None
        self._lose_reference()

    def _lose_reference(self):
        self.last_rise: int | None = None
        self.period = 0.0
        self.slot: int | None = None
        self.synced = False
        self.normal_count = 0

    def observe(self, t: int, level: bool) -> int | None:
        """Return a tooth number ONLY on a locked rising edge."""
        if self.last_rise is not None:
            timeout = min(150_000, 4.5 * self.period + STEP_US) if self.period else 150_000
            if t - self.last_rise > timeout:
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

    def status(self, t: int) -> Status:
        if not self.synced or self.last_rise is None or self.slot is None:
            return Status(False, 0, 0)
        return locked_status(self.slot, self.period, t - self.last_rise)


class PinTimer:
    """A pulse is latched at arm time; a new map cannot stretch it."""
    def __init__(self):
        self.clear()

    def clear(self):
        self.begin = self.end = 0

    def arm(self, now: int, begin: int, end: int, expires: int):
        # Quantize to the same boundaries on which the plant samples the pins.
        begin = ((max(now, begin) + STEP_US - 1) // STEP_US) * STEP_US
        if self.end <= now and begin < expires and begin < end:
            self.begin, self.end = begin, end

    def level(self, now: int) -> bool:
        return self.begin <= now < self.end


class Reflex:
    MAX_DWELL_US = 4000

    def __init__(self, decoder=None):
        self.decoder = Decoder() if decoder is None else decoder
        self.coils = [PinTimer() for _ in COMPRESSION_TDC]
        self.injectors = [PinTimer() for _ in COMPRESSION_TDC]
        self.last_injection_tooth = [None for _ in COMPRESSION_TDC]
        self.injector_requested_us = 0
        self.injector_scheduled_us = 0
        self.injection_limited = False

    def drive(self, t: int, tooth: int | None, cmd: Setpoints | None,
              cam: CamDecoder | None = None) -> Outputs:
        coils = 0
        phased = cam is not None and cam.phase_synced
        cycle = 720 if phased else 360
        angle = tooth * PITCH + (cam.half * 360 if phased else 0) if tooth is not None else None
        for cylinder, (tdc, coil) in enumerate(zip(COMPRESSION_TDC, self.coils)):
            if not self.decoder.synced:
                coil.clear()
                continue
            if angle is not None and cmd is not None and t < cmd.valid_until_us:
                before_tdc = (tdc - angle) % cycle
                if before_tdc == cmd.spark_reference_deg:
                    # Predict spark from a measured tooth BEFORE TDC, not from
                    # the true plant angle. No firmware callback at either edge.
                    delay = (before_tdc - cmd.advance_deg) * self.decoder.period / PITCH
                    fire = t + round(delay)
                    dwell = min(cmd.dwell_us, self.MAX_DWELL_US)
                    coil.arm(t, fire - dwell, fire, cmd.valid_until_us)
            if coil.level(t):
                coils |= 1 << cylinder
        return Outputs(coils, self._drive_injectors(t, tooth, cmd, cam))

    def _drive_injectors(self, t, tooth, cmd, cam):
        self.injector_requested_us = 0
        self.injector_scheduled_us = 0
        self.injection_limited = False
        if not self.decoder.synced:
            for timer in self.injectors:
                timer.clear()
            self.last_injection_tooth = [None for _ in COMPRESSION_TDC]
            return 0

        if tooth is not None and cmd is not None and t < cmd.valid_until_us:
            phased = cam is not None and cam.phase_synced
            cycle, advance = (720, cmd.sequential_injection_deg) if phased else (360, 90)
            angle = tooth * PITCH + (cam.half * 360 if phased else 0)
            # Setpoints express one revolution's dose. Sequential mode combines
            # two doses, preserving fuel per 720-degree cycle.
            requested = max(0, cmd.injector_us * (2 if phased else 1))
            requested = ((requested + STEP_US - 1) // STEP_US) * STEP_US
            # Leave one sampled low interval before this channel's next event.
            interval = self.decoder.period * cycle / PITCH
            available = max(0, int(interval // STEP_US) * STEP_US - STEP_US)
            width = min(requested, available)
            self.injector_requested_us = requested
            self.injector_scheduled_us = width
            self.injection_limited = requested > available
            for cylinder, tdc in enumerate(COMPRESSION_TDC):
                if (tdc - angle) % cycle != advance:
                    continue
                timer = self.injectors[cylinder]
                if width <= 0:
                    continue
                if timer.end > t:
                    # A speed increase or mode change can overtake a latched pulse.
                    self.injection_limited = True
                    self.injector_scheduled_us = 0
                    continue
                if cam is not None:
                    # A mode change can put the next event only 180 degrees away.
                    position = cam.revolutions * SLOTS + tooth
                    previous = self.last_injection_tooth[cylinder]
                    if previous is not None and position - previous < SLOTS:
                        continue
                    self.last_injection_tooth[cylinder] = position
                timer.arm(t, t, t + width, cmd.valid_until_us)
        return sum(1 << cylinder for cylinder, timer in enumerate(self.injectors) if timer.level(t))
