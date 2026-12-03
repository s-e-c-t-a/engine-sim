"""Shared configuration (not plant state). Synthetic test fixture, NOT VAZ calibration."""
from dataclasses import dataclass

NAME = "test-i4-60-2"
PROFILE_ID = 1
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
