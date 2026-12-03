"""Deterministic 36-1 test wheel; this is NOT a VAZ-21126 sensor profile."""


class Wheel36Minus1:
    def __init__(self, clock_hz: int, rpm: int):
        if clock_hz <= 0 or rpm <= 0 or rpm * 72 > 60 * clock_hz:
            raise ValueError("rpm must allow at least one tick per half tooth")
        self.clock_hz = clock_hz
        self.rpm = rpm
        self.slot = 0
        self.phase = 0
        self.start = 0

    def _time(self) -> int:
        # Integer arithmetic avoids accumulated floating-point drift.
        return ((2 * self.slot + self.phase) * 60 * self.clock_hz) // (72 * self.rpm)

    def edges(self, start: int, ticks: int) -> list[tuple[int, int]]:
        if start != self.start or ticks <= 0:
            raise ValueError("wheel windows must be consecutive and nonempty")
        end = start + ticks
        result = []
        while self._time() < end:
            when = self._time()
            if when < start:
                raise RuntimeError("wheel time moved backwards")
            result.append((when - start, 1 if self.phase == 0 else 0))
            if self.phase == 0:
                self.phase = 1
            else:
                self.phase = 0
                self.slot += 1
                if self.slot % 36 == 35:
                    self.slot += 1
        self.start = end
        return result
