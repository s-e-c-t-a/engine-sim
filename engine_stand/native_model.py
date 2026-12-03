"""Local C ABI for the C++ plant. The UDP ECU never sees this interface."""
from array import array
import ctypes as c
from pathlib import Path
import sys

from .profile import Outputs, STEP_US, cam_level, crank_level

AUDIO_HZ = 44100
_ABI_VERSION = 2


class State(c.Structure):
    _fields_ = [("phase_degrees", c.c_double), ("rpm", c.c_double),
                ("manifold_kpa", c.c_double), ("piston_mm", c.c_double * 4),
                ("cylinder_kpa", c.c_double * 4), ("fuel_mg", c.c_double)]


class NativeEngine:
    def __init__(self, path: Path, initial_angle: float):
        lib = c.CDLL(str(path.resolve(strict=True)))
        handle = c.c_void_p
        lib.engine_stand_abi.argtypes = []
        lib.engine_stand_abi.restype = c.c_int
        lib.engine_stand_step_us.argtypes = []
        lib.engine_stand_step_us.restype = c.c_int
        if lib.engine_stand_abi() != _ABI_VERSION or lib.engine_stand_step_us() != STEP_US:
            raise ValueError("native plant ABI or virtual step does not match the stand")

        lib.engine_stand_create.argtypes = [c.c_double]
        lib.engine_stand_create.restype = handle
        lib.engine_stand_destroy.argtypes = [handle]
        lib.engine_stand_destroy.restype = None
        lib.engine_stand_read_state.argtypes = [handle, c.POINTER(State)]
        lib.engine_stand_read_state.restype = None
        lib.engine_stand_step.argtypes = [handle, c.c_uint8, c.c_uint8, c.c_int, c.c_int, c.c_double]
        lib.engine_stand_step.restype = c.c_int
        lib.engine_stand_read_audio.argtypes = [handle, c.POINTER(c.c_int16), c.c_int]
        lib.engine_stand_read_audio.restype = c.c_int

        self.lib = lib
        self.time_us = 0
        self.state = State()
        self._pcm = (c.c_int16 * 8192)()
        self._spark_lambda = (c.c_double * 4)()
        self._read_combustion = getattr(lib, "engine_stand_read_combustion", None)
        if self._read_combustion is not None:
            self._read_combustion.argtypes = [handle, c.POINTER(c.c_double)]
            self._read_combustion.restype = c.c_double
        self._handle = lib.engine_stand_create(initial_angle)
        if not self._handle:
            raise RuntimeError("could not initialize the native engine")
        self.lib.engine_stand_read_state(self._handle, c.byref(self.state))

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    def close(self):
        if self._handle:
            self.lib.engine_stand_destroy(self._handle)
            self._handle = None

    @property
    def angle(self) -> float:
        return self.state.phase_degrees

    @property
    def rpm(self) -> float:
        return self.state.rpm

    @property
    def ckp(self) -> bool:
        return crank_level(self.angle)

    @property
    def cam(self) -> bool:
        return cam_level(self.angle)

    def set_throttle(self, opening: float) -> None:
        if not self._handle:
            raise RuntimeError("native engine is closed")
        if not 0 <= opening <= 1:
            raise ValueError("throttle opening must be in [0, 1]")
        try:
            setter = self.lib.engine_stand_set_throttle
        except AttributeError as exc:
            raise RuntimeError("rebuild engine-sim-stand to use throttle control") from exc
        setter.argtypes = [c.c_void_p, c.c_double]
        setter.restype = None
        setter(self._handle, opening)

    def advance(self, pins: Outputs, starter: bool, load_nm: float,
                ignition_on: bool = True) -> int:
        if not self._handle:
            raise RuntimeError("native engine is closed")
        mask = self.lib.engine_stand_step(self._handle, pins.coils, pins.injectors,
                                          int(starter), int(ignition_on), load_nm)
        if mask == -2:
            raise RuntimeError(f"native physics left the CKP sampling envelope at t={self.time_us} us")
        if not 0 <= mask <= 15:
            raise RuntimeError(f"invalid native step at t={self.time_us} us")
        self.time_us += STEP_US
        self.lib.engine_stand_read_state(self._handle, c.byref(self.state))
        return mask

    def drain_pcm(self) -> bytes:
        """Little-endian signed mono PCM. Call at least every 100 virtual ms."""
        if not self._handle:
            raise RuntimeError("native engine is closed")
        count = self.lib.engine_stand_read_audio(self._handle, self._pcm, len(self._pcm))
        if not 0 <= count <= len(self._pcm):
            raise RuntimeError("invalid native audio sample count")
        data = c.string_at(self._pcm, count * 2)
        if sys.byteorder == "big":
            samples = array("h")
            samples.frombytes(data)
            samples.byteswap()
            return samples.tobytes()
        return data

    def combustion_diagnostics(self) -> tuple:
        if self._read_combustion is None:
            return ("", "", "", "", "")
        net_nm = self._read_combustion(self._handle, self._spark_lambda)
        return (net_nm, *(value if value >= 0 else "" for value in self._spark_lambda))
