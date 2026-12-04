"""Shared configuration (not plant state). Synthetic test fixture, NOT VAZ calibration."""
from dataclasses import dataclass

NAME = "test-i4-60-2"
PROFILE_ID = 1
# ECU clock and physics/reporting interval are independent.
ECU_CLOCK_HZ = 100_000_000
US_PER_SECOND = 1_000_000
STEP_US = 100
SLOTS = 60
MISSING = 2
PITCH = 360 // SLOTS
PRESENT = SLOTS - MISSING
CAM_LOW_START_DEG = 123
CAM_LOW_END_DEG = 141

# (mechanical TDC in degrees, cylinder mask); bit 0 = cylinder 1.
COMPRESSION_TDC = (0, 540, 180, 360)
PAIRS = ((0, 0b1001), (180, 0b0110))

def ecu_ticks_per_us(clock_hz: int) -> int:
    if type(clock_hz) is not int or not US_PER_SECOND <= clock_hz <= 0xFFFFFFFF or clock_hz % US_PER_SECOND:
        raise ValueError("the ECU clock must be a positive whole number of MHz")
    return clock_hz // US_PER_SECOND


def crank_level(angle_deg: float) -> bool:
    """Conditioned digital CKP. First rising edge after the gap = pair 1/4 TDC."""
    return ((angle_deg // PITCH) % SLOTS < PRESENT and angle_deg % PITCH < PITCH / 2)


def cam_level(angle_deg: float) -> bool:
    """Synthetic active-low cam pulse, once per 720 crank degrees."""
    return not CAM_LOW_START_DEG <= angle_deg % 720 < CAM_LOW_END_DEG


@dataclass(frozen=True)
class Outputs:
    coils: int = 0
    injectors: int = 0
