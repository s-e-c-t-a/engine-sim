"""Forward-rotating four-stroke lumped crank model for the synthetic stand."""
from dataclasses import dataclass
import math

from .profile import Outputs, PITCH, PRESENT, SLOTS, STEP_US

# Compression TDC by cylinder, not visible to the ECU. Firing order 1-3-4-2.
_COMPRESSION_TDC = (0, 540, 180, 360)
_DT = STEP_US / 1e6
_INERTIA = 0.16                 # kg m²
_FLOW_MG_PER_S = 2000.0         # open injector
_WORK_J_PER_MG = 9.0            # effective work, not fuel heating value
_POWER_ARC = 145.0              # duration of positive torque in crank degrees
# Integral of sin(pi * angle / arc) over the stroke, in radians.
_POWER_INTEGRAL = 2 * math.radians(_POWER_ARC) / math.pi


def crank_level(angle_deg: float) -> bool:
    """Conditioned digital CKP. First rising edge after the gap = pair 1/4 TDC."""
    return ((angle_deg // PITCH) % SLOTS < PRESENT and angle_deg % PITCH < PITCH / 2)


@dataclass
class Cylinder:
    port_mg: float = 0.0
    charge_mg: float = 0.0
    coil_since_us: int | None = None
    burn_tdc: float = 0.0
    peak_nm: float = 0.0

    def spark(self, angle: float, tdc: int, dwell_us: int) -> bool:
        # Positive before compression TDC; the wasted spark is ~360° away.
        advance = (tdc - angle + 360) % 720 - 360
        if not (-3 <= advance <= 32 and 500 <= dwell_us <= 5000 and self.charge_mg > 0):
            return False
        work = self.charge_mg * _WORK_J_PER_MG * (1 - abs(advance - 12) / 50)
        self.burn_tdc = angle + advance
        self.peak_nm = work / _POWER_INTEGRAL
        self.charge_mg = 0.0
        return True

    def torque(self, angle: float) -> float:
        phase = (angle - self.burn_tdc) / _POWER_ARC
        if 0 < phase < 1:
            return self.peak_nm * math.sin(math.pi * phase)
        return 0.0


class Engine:
    """The time master. No scheduled RPM, no automatic ignition or idle floor."""
    def __init__(self, initial_angle_deg: float = 0):
        self.angle = initial_angle_deg
        self.omega = 0.0
        self.time_us = 0
        self.cylinders = [Cylinder() for _ in _COMPRESSION_TDC]

    @property
    def rpm(self) -> float:
        return self.omega * 60 / math.tau

    @property
    def ckp(self) -> bool:
        return crank_level(self.angle)

    def advance(self, pins: Outputs, starter: bool, load_nm: float) -> int:
        """Apply pins for [t, t+dt). Return mask of charges ignited at t."""
        fired = 0
        starter_nm = 36 * max(0.0, 1 - self.rpm / 450) if starter else 0.0
        torque = starter_nm - (5.0 + 0.12 * self.omega + load_nm)
        for i, (cyl, tdc) in enumerate(zip(self.cylinders, _COMPRESSION_TDC)):
            bit = 1 << i
            if pins.injectors & bit:
                cyl.port_mg = min(16.0, cyl.port_mg + _FLOW_MG_PER_S * _DT)
            if pins.coils & bit:
                if cyl.coil_since_us is None:
                    cyl.coil_since_us = self.time_us
            elif cyl.coil_since_us is not None:
                if cyl.spark(self.angle, tdc, self.time_us - cyl.coil_since_us):
                    fired |= bit
                cyl.coil_since_us = None
            torque += cyl.torque(self.angle)

        omega = max(0.0, self.omega + torque * _DT / _INERTIA)
        delta = math.degrees((self.omega + omega) * 0.5 * _DT)
        if delta >= PITCH / 2:
            raise ValueError("outside test profile: crank step could skip a CKP edge")
        new_angle = self.angle + delta
        for cyl, tdc in zip(self.cylinders, _COMPRESSION_TDC):
            # Close intake once per 720°, at BDC before compression.
            offset = 180 - tdc
            if (self.angle + offset) // 720 != (new_angle + offset) // 720:
                cyl.charge_mg, cyl.port_mg = cyl.port_mg, 0.0

        self.angle, self.omega = new_angle, omega
        self.time_us += STEP_US
        return fired
