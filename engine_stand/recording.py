"""Export simulation-time audio and sampled mechanical state, never pace the plant."""
import json
from pathlib import Path
import wave

from .native_model import AUDIO_HZ, NativeEngine
from .profile import NAME, Outputs
from .run import StepSignals
from .strategy import Status

_FRAME_US = 5000
_AUDIO_BLOCK_US = 100_000
_IDLE = StepSignals(Outputs(), Status(False, 0, 0), 0, False, 0.0)


class Recording:
    def __init__(self, directory: Path, engine: NativeEngine):
        self.directory, self.engine = directory, engine
        self.frames: list[dict] = []
        self.pending_burn = 0
        self.last = _IDLE

    def __enter__(self):
        self.directory.mkdir(parents=True, exist_ok=True)
        self.wav = wave.open(str(self.directory / "engine.wav"), "wb")
        self.wav.setparams((1, 2, AUDIO_HZ, 0, "NONE", "not compressed"))
        self.append_frame(_IDLE)
        return self

    def __exit__(self, exc_type, *_):
        try:
            if exc_type is None:
                self.wav.writeframesraw(self.engine.drain_pcm())
                if self.frames[-1]["t"] < self.engine.time_us:
                    self.append_frame(self.last)
        finally:
            self.wav.close()
        if exc_type is None:
            data = json.dumps({"profile": NAME, "frames": self.frames},
                              allow_nan=False, separators=(",", ":"))
            template = Path(__file__).with_name("replay.html").read_text(encoding="utf-8")
            (self.directory / "replay.html").write_text(
                template.replace("/*__STAND_RECORDING__*/", data), encoding="utf-8")

    def observe(self, sample: StepSignals):
        t = self.engine.time_us
        self.pending_burn |= sample.burn
        self.last = sample
        if t % _FRAME_US == 0:
            self.append_frame(sample)
        if t % _AUDIO_BLOCK_US == 0:
            self.wav.writeframesraw(self.engine.drain_pcm())

    def append_frame(self, sample: StepSignals):
        e, s = self.engine, self.engine.state
        self.frames.append({
            "t": e.time_us, "angle": round(e.angle % 720, 4), "rpm": round(e.rpm, 1),
            "map": round(s.manifold_kpa, 1), "fuel": round(s.fuel_mg, 1),
            "piston": [round(x, 3) for x in s.piston_mm],
            "pressure": [round(x, 1) for x in s.cylinder_kpa],
            "coils": sample.pins.coils, "injectors": sample.pins.injectors,
            "sync": sample.status.synced, "burn": self.pending_burn,
            "starter": sample.starter, "load": sample.load_nm,
        })
        self.pending_burn = 0
