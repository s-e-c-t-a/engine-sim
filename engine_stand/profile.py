"""Shared configuration (not plant state). Synthetic test fixture, NOT VAZ calibration."""
from dataclasses import dataclass

NAME = "test-i4-60-2"
PROFILE_ID = 1
STEP_US = 100
SLOTS = 60
MISSING = 2
PITCH = 360 // SLOTS
PRESENT = SLOTS - MISSING

# (mechanical TDC in degrees, cylinder mask); bit 0 = cylinder 1.
PAIRS = ((0, 0b1001), (180, 0b0110))


@dataclass(frozen=True)
class Outputs:
    coils: int = 0
    injectors: int = 0
