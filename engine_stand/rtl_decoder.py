"""Local interface to the Verilated CKP decoder in the ECU process."""
import ctypes as c
from pathlib import Path

from .profile import STEP_US
from .reflex import locked_status
from .strategy import Status


class _Snapshot(c.Structure):
    _fields_ = [("period_us_q8", c.c_uint32), ("elapsed_us", c.c_uint32),
                ("synced", c.c_uint8), ("slot", c.c_uint8), ("tooth_valid", c.c_uint8)]


class RtlDecoder:
    def __init__(self, library: str | Path):
        self._lib = c.CDLL(str(Path(library).resolve(strict=True)))
        self._lib.stand_ckp_new.argtypes = []
        self._lib.stand_ckp_new.restype = c.c_void_p
        self._lib.stand_ckp_free.argtypes = [c.c_void_p]
        self._lib.stand_ckp_free.restype = None
        self._lib.stand_ckp_tick.argtypes = [c.c_void_p, c.c_uint8, c.POINTER(_Snapshot)]
        self._lib.stand_ckp_tick.restype = None
        self._state = _Snapshot()
        self._sample_us = -STEP_US
        self._handle = self._lib.stand_ckp_new()
        if not self._handle:
            raise RuntimeError("could not initialize RTL decoder")

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        if self._handle:
            self._lib.stand_ckp_free(self._handle)
            self._handle = None

    @property
    def period(self) -> float:
        return self._state.period_us_q8 / 256

    @property
    def synced(self) -> bool:
        return bool(self._state.synced)

    def observe(self, t: int, level: bool) -> int | None:
        if not self._handle:
            raise RuntimeError("RTL decoder is closed")
        if t != self._sample_us + STEP_US:
            raise ValueError("RTL decoder requires consecutive 100 us samples starting at zero")
        self._lib.stand_ckp_tick(self._handle, level, c.byref(self._state))
        self._sample_us = t
        return self._state.slot if self._state.tooth_valid else None

    def status(self, t: int) -> Status:
        if not self.synced:
            return Status(False, 0, 0)
        elapsed_us = self._state.elapsed_us + (t - self._sample_us)
        return locked_status(self._state.slot, self.period, elapsed_us)
