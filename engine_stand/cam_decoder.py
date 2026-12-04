"""Phase recognition for the synthetic active-low cam sensor."""
from .profile import CAM_LOW_END_DEG, CAM_LOW_START_DEG, PITCH

_ANGLE_TOLERANCE_DEG = 9
# The latest tolerated falling edge plus the longest tolerated low pulse.
_PULSE_TIMEOUT_SLOT = (CAM_LOW_END_DEG + 2 * _ANGLE_TOLERANCE_DEG) // PITCH + 1


class CamDecoder:
    def __init__(self):
        self.level = None
        self.revolutions = 0
        self.last_pulse = None
        self.low_start = None
        self.phase_synced = False
        self.phase_revolution = 0

    def observe(self, level, tooth, status):
        previous = self.level
        self.level = level
        if not status.synced:
            self.revolutions = 0
            self.last_pulse = None
            self.low_start = None
            self.phase_synced = False
            return
        if tooth == 0:
            self.revolutions += 1
        if (tooth == _PULSE_TIMEOUT_SLOT and self.last_pulse is not None
                and self.revolutions - self.last_pulse == 2):
            self.phase_synced = False
            self.last_pulse = None
            self.low_start = None
        angle = status.crank_d10 / 10
        if previous is True and not level:
            if not (CAM_LOW_START_DEG - _ANGLE_TOLERANCE_DEG <= angle
                    <= CAM_LOW_START_DEG + _ANGLE_TOLERANCE_DEG):
                self.phase_synced = False
                self.last_pulse = None
                self.low_start = None
                return
            if self.phase_synced and self.revolutions - self.last_pulse != 2:
                self.phase_synced = False
                self.last_pulse = None
            self.low_start = (self.revolutions, angle)
        elif previous is False and level:
            if self.low_start is None:
                return
            revolution, start = self.low_start
            self.low_start = None
            width = CAM_LOW_END_DEG - CAM_LOW_START_DEG
            if (revolution != self.revolutions or
                    not width - _ANGLE_TOLERANCE_DEG <= angle - start <= width + _ANGLE_TOLERANCE_DEG):
                self.phase_synced = False
                self.last_pulse = None
                return
            if self.last_pulse is not None:
                self.phase_synced = revolution - self.last_pulse == 2
            self.last_pulse = revolution
            self.phase_revolution = revolution

    @property
    def half(self):
        return (self.revolutions - self.phase_revolution) % 2

    def cycle_angle(self, crank_d10):
        if not self.phase_synced:
            return None
        return crank_d10 + 3600 * self.half
