"""Local C ABI for the C++ plant. The UDP ECU never sees this interface."""
from array import array
import ctypes as c
from pathlib import Path
import sys

from .profile import ECU_CLOCK_HZ, Outputs, STEP_US, cam_level, crank_level, ecu_ticks_per_us
from .sensors import WidebandSensorModel

AUDIO_HZ = 44100
_ABI_VERSION = 3


class State(c.Structure):
    _fields_ = [("phase_degrees", c.c_double), ("rpm", c.c_double),
                ("manifold_kpa", c.c_double), ("piston_mm", c.c_double * 4),
                ("cylinder_kpa", c.c_double * 4), ("fuel_mg", c.c_double),
                ("manifold_kelvin", c.c_double)]


class Charge(c.Structure):
    _fields_ = [("air_equivalent_mg", c.c_double), ("cylinder_fuel_mg", c.c_double),
                ("injected_fuel_mg", c.c_double)]


class PinChange(c.Structure):
    _fields_ = [("tick", c.c_uint32), ("coils", c.c_uint8), ("injectors", c.c_uint8)]


class IntakeClosure(c.Structure):
    _fields_ = [(name, c.c_double) for name in (
        "phase_degrees", "plenum_kpa", "plenum_kelvin", "runner_kpa", "runner_kelvin",
        "cylinder_kpa", "cylinder_kelvin", "volume_cc", "air_equivalent_mg",
        "before_open_mg", "intake_net_mg")]


class NativeEngine:
    def __init__(self, path: Path, initial_angle: float, *, clock_hz: int = ECU_CLOCK_HZ):
        self.clock_hz = clock_hz
        self.ticks_per_us = ecu_ticks_per_us(clock_hz)
        self.time_tick = 0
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
        self._timed_step = getattr(lib, "engine_stand_timed_step", None)
        if self._timed_step is not None:
            self._timed_step.argtypes = [
                handle, c.POINTER(PinChange), c.c_uint32, c.c_uint32, c.c_int, c.c_int, c.c_double,
            ]
            self._timed_step.restype = c.c_int
        self._signed_rpm = getattr(lib, "engine_stand_signed_rpm", None)
        if self._signed_rpm is not None:
            self._signed_rpm.argtypes = [handle]
            self._signed_rpm.restype = c.c_double
        lib.engine_stand_read_audio.argtypes = [handle, c.POINTER(c.c_int16), c.c_int]
        lib.engine_stand_read_audio.restype = c.c_int

        self.lib = lib
        self._set_idle_bypass = getattr(lib, "engine_stand_set_idle_bypass", None)
        if self._set_idle_bypass is not None:
            self._set_idle_bypass.argtypes = [handle, c.c_double]
            self._set_idle_bypass.restype = c.c_int
        self.state = State()
        self._pcm = (c.c_int16 * 8192)()
        self._spark_lambda = (c.c_double * 4)()
        self._read_collector_lambda = getattr(lib, "engine_stand_read_collector_lambda", None)
        if self._read_collector_lambda is not None:
            self._read_collector_lambda.argtypes = [handle]
            self._read_collector_lambda.restype = c.c_double
        self._wideband = WidebandSensorModel()
        self.collector_lambda: float | None = None
        self.wideband_lambda: float | None = None
        self._spark_charge = (Charge * 4)()
        self._read_charge = getattr(lib, "engine_stand_read_charge", None)
        if self._read_charge is not None:
            self._read_charge.argtypes = [handle, c.POINTER(Charge)]
            self._read_charge.restype = None
        self._intake_closure = (IntakeClosure * 4)()
        self._read_intake_closure = getattr(lib, "engine_stand_read_intake_closure", None)
        if self._read_intake_closure is not None:
            self._read_intake_closure.argtypes = [handle, c.POINTER(IntakeClosure)]
            self._read_intake_closure.restype = None
        self._read_combustion = getattr(lib, "engine_stand_read_combustion", None)
        if self._read_combustion is not None:
            self._read_combustion.argtypes = [handle, c.POINTER(c.c_double)]
            self._read_combustion.restype = c.c_double
        self._read_brake_torque = getattr(lib, "engine_stand_read_brake_torque", None)
        if self._read_brake_torque is not None:
            self._read_brake_torque.argtypes = [handle]
            self._read_brake_torque.restype = c.c_double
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
    def time_us(self) -> int:
        return self.time_tick // self.ticks_per_us

    @property
    def rpm(self) -> float:
        return self.state.rpm

    @property
    def signed_rpm(self) -> float:
        if not self._handle or self._signed_rpm is None:
            raise RuntimeError("rebuild engine-sim-stand for signed crank speed")
        return self._signed_rpm(self._handle)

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

    def set_idle_bypass(self, opening: float) -> None:
        if not self._handle:
            raise RuntimeError("native engine is closed")
        if self._set_idle_bypass is None:
            raise RuntimeError("rebuild engine-sim-stand to use the idle bypass")
        if self._set_idle_bypass(self._handle, opening):
            raise ValueError("idle bypass opening must be in [0, 1]")

    def advance(self, pins: Outputs, starter: bool, load_nm: float,
                ignition_on: bool = True) -> int:
        if not self._handle:
            raise RuntimeError("native engine is closed")
        mask = self.lib.engine_stand_step(self._handle, pins.coils, pins.injectors,
                                          int(starter), int(ignition_on), load_nm)
        if mask == -2:
            raise RuntimeError(f"native physics left the CKP sampling envelope at t={self.time_us} us")
        return self._finish_interval(mask, STEP_US * self.ticks_per_us)

    def advance_timed(self, changes: list[tuple[int, Outputs]], starter: bool, load_nm: float,
                      ignition_on: bool = True) -> int:
        if not self._handle:
            raise RuntimeError("native engine is closed")
        if self._timed_step is None:
            raise RuntimeError("rebuild engine-sim-stand for timestamped output events")
        events = (PinChange * len(changes))(*(PinChange(t, p.coils, p.injectors) for t, p in changes))
        mask = self._timed_step(self._handle, events, len(changes), self.clock_hz,
                                int(starter), int(ignition_on), load_nm)
        return self._finish_interval(mask, STEP_US * self.ticks_per_us)

    def _finish_interval(self, mask: int, ticks: int) -> int:
        if not 0 <= mask <= 15:
            raise RuntimeError(f"invalid native interval at ECU tick {self.time_tick}")
        self.time_tick += ticks
        self.lib.engine_stand_read_state(self._handle, c.byref(self.state))
        if self._read_collector_lambda is not None:
            collector = self._read_collector_lambda(self._handle)
            self.collector_lambda = collector if collector >= 0 else None
            self.wideband_lambda = self._wideband.advance(self.collector_lambda, ticks / self.clock_hz)
        return mask

    def set_intake_temperature(self, celsius: float) -> None:
        setter = self.lib.engine_stand_set_intake_temperature
        setter.argtypes = [c.c_void_p, c.c_double]
        setter.restype = c.c_int
        if setter(self._handle, celsius + 273.15):
            raise ValueError("intake temperature must be between 150 and 500 K")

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

    def brake_torque_nm(self) -> float | None:
        if not self._handle:
            raise RuntimeError("native engine is closed")
        if self._read_brake_torque is None:
            return None
        return self._read_brake_torque(self._handle)

    def charge_diagnostics(self) -> tuple[Charge, ...]:
        if self._read_charge is None:
            raise RuntimeError("rebuild engine-sim-stand to record cylinder charge")
        self._read_charge(self._handle, self._spark_charge)
        return tuple(self._spark_charge)

    def intake_closure_diagnostics(self) -> tuple[IntakeClosure, ...]:
        if self._read_intake_closure is None:
            raise RuntimeError("rebuild engine-sim-stand to record intake valve closure")
        self._read_intake_closure(self._handle, self._intake_closure)
        return tuple(self._intake_closure)
