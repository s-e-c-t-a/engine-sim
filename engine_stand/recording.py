"""Export simulation-time audio and sampled mechanical state, never pace the plant."""
import json
import math
from array import array
from pathlib import Path
import wave

from .native_model import AUDIO_HZ, NativeEngine
from .profile import NAME, STEP_US, Outputs
from .run import StepSignals
from .strategy import Status
from .air_charge import decode_air_sample
from .sensors import adc_voltage

_FRAME_US = 5000
_AUDIO_BLOCK_US = 100_000
_IDLE = StepSignals(Outputs(), Status(False, 0, 0), 0, False, 0.0,
                    ignition_on=False, engine_mode="OFF")


class Recording:
    def __init__(self, directory: Path, engine: NativeEngine):
        self.directory, self.engine = directory, engine
        self.frames: list[dict] = []
        self.signal_events: list[list] = []
        self.ckp_edges: list[tuple[int, bool]] = []
        self.last_signal_state: tuple | None = None
        self.pending_burn = 0
        self.last = _IDLE
        self.audio_sample_index = 0
        self.audio_event_index = 0
        self.audio_frame_index = 0
        self.audio_starter = False
        self.audio_pump = False
        self.audio_starter_was_on = False
        self.audio_click_remaining = 0
        self.audio_click_total = 1
        self.audio_click_phase = 0.0
        self.pump_phase = 0.0
        self.pump_whistle_phase = 0.0
        self.starter_phase = 0.0
        self.pump_envelope = 0.0
        self.starter_envelope = 0.0
        self.pump_motor_lpf = 0.0
        self.pump_noise_lpf_1500 = 0.0
        self.pump_noise_lpf_6000 = 0.0
        self.pump_noise_rng = 0xA341316C
        self.pump_lpf_1000_alpha = 1.0 - math.exp(-2 * math.pi * 1000 / AUDIO_HZ)
        self.pump_lpf_1500_alpha = 1.0 - math.exp(-2 * math.pi * 1500 / AUDIO_HZ)
        self.pump_lpf_6000_alpha = 1.0 - math.exp(-2 * math.pi * 6000 / AUDIO_HZ)

    def __enter__(self):
        self.directory.mkdir(parents=True, exist_ok=True)
        self.wav = wave.open(str(self.directory / "engine.wav"), "wb")
        self.wav.setparams((1, 2, AUDIO_HZ, 0, "NONE", "not compressed"))
        self.append_frame(_IDLE)
        self.signal_events.append([0, False, None, 0, 0, False, False, "OFF", None, None])
        self.last_signal_state = tuple(self.signal_events[0][1:])
        return self

    def __exit__(self, exc_type, *_):
        try:
            if exc_type is None:
                self._write_audio(self.engine.drain_pcm())
                if self.frames[-1]["t"] < self.engine.time_us:
                    self.append_frame(self.last)
        finally:
            self.wav.close()
        if exc_type is None:
            data = json.dumps({"profile": NAME, "frames": self.frames,
                               "signals": self.signal_events, "ckp": self.ckp_edges},
                              allow_nan=False, separators=(",", ":"))
            template = Path(__file__).with_name("replay.html").read_text(encoding="utf-8")
            (self.directory / "replay.html").write_text(
                template.replace("/*__STAND_RECORDING__*/", data), encoding="utf-8")

    def observe(self, sample: StepSignals):
        t = self.engine.time_us
        if sample.edges is None:
            self._signal(t, sample, sample.ckp, sample.cam,
                         sample.pins.injectors, sample.pins.coils, sample.status.phase_d10 is not None)
        else:
            start = t - STEP_US
            rate = self.engine.ticks_per_us
            previous = self.last_signal_state
            assert previous is not None
            if not sample.edges or sample.edges[0].tick > start * rate:
                # Driver inputs are held across the interval, even when no pin changes.
                self._signal(start, sample, None, previous[7], previous[2], previous[3], previous[8])
            for edge in sample.edges:
                self._signal(edge.tick / rate, sample, edge.ckp, edge.cam,
                             edge.injectors, edge.coils, edge.phase_synced)
        self.pending_burn |= sample.burn
        self.last = sample
        if t % _FRAME_US == 0:
            self.append_frame(sample)
        if t % _AUDIO_BLOCK_US == 0:
            self._write_audio(self.engine.drain_pcm())

    def _signal(self, t, sample, ckp, cam, injectors, coils, phase_synced):
        if ckp is not None and (not self.ckp_edges or ckp != self.ckp_edges[-1][1]):
            self.ckp_edges.append((t, ckp))
        state = (sample.starter, sample.throttle, injectors, coils, sample.ignition_on,
                 sample.pump_on, sample.engine_mode, cam, phase_synced if cam is not None else None)
        if state != self.last_signal_state:
            self.signal_events.append([t, *state])
            self.last_signal_state = state

    def _write_audio(self, pcm: bytes) -> None:
        """Mix deterministic pump and starter sounds into the plant exhaust PCM."""
        samples = array("h")
        samples.frombytes(pcm)
        rate = AUDIO_HZ
        pump_attack = 1.0 - math.exp(-1.0 / (0.035 * rate))
        pump_release = 1.0 - math.exp(-1.0 / (0.075 * rate))
        starter_attack = 1.0 - math.exp(-1.0 / (0.018 * rate))
        starter_release = 1.0 - math.exp(-1.0 / (0.055 * rate))
        event_rate = 1_000_000 / rate
        for i, exhaust in enumerate(samples):
            sample_index = self.audio_sample_index + i
            time_us = sample_index * event_rate
            while (self.audio_event_index < len(self.signal_events) and
                   self.signal_events[self.audio_event_index][0] <= time_us):
                event = self.signal_events[self.audio_event_index]
                self.audio_starter = bool(event[1])
                self.audio_pump = bool(event[6])
                if self.audio_starter and not self.audio_starter_was_on:
                    self.audio_click_remaining = self.audio_click_total = round(0.012 * rate)
                    self.audio_click_phase = 0.0
                elif not self.audio_starter and self.audio_starter_was_on:
                    self.audio_click_remaining = self.audio_click_total = round(0.007 * rate)
                    self.audio_click_phase = 0.0
                self.audio_starter_was_on = self.audio_starter
                self.audio_event_index += 1

            while (self.audio_frame_index + 1 < len(self.frames) and
                   self.frames[self.audio_frame_index + 1]["t"] <= time_us):
                self.audio_frame_index += 1
            f0 = self.frames[self.audio_frame_index]
            f1 = self.frames[min(self.audio_frame_index + 1, len(self.frames) - 1)]
            frame_span = max(1, f1["t"] - f0["t"])
            fraction = max(0.0, min(1.0, (time_us - f0["t"]) / frame_span))
            rpm = f0["rpm"] + (f1["rpm"] - f0["rpm"]) * fraction
            angle_delta = (f1["angle"] - f0["angle"]) % 720.0
            angle = (f0["angle"] + angle_delta * fraction) % 720.0

            self.pump_envelope += ((1.0 if self.audio_pump else 0.0) - self.pump_envelope) * (
                pump_attack if self.audio_pump else pump_release)
            self.starter_envelope += ((1.0 if self.audio_starter else 0.0) - self.starter_envelope) * (
                starter_attack if self.audio_starter else starter_release)

            # Pump layers: brush motor pulse (150-300 Hz) LPF'd near 1 kHz,
            # a narrow 3.5 kHz whistle, and fuel-flow noise band-limited 1.5-6 kHz.
            pump_hz = 210.0
            self.pump_phase = (self.pump_phase + 2 * math.pi * pump_hz / rate) % (2 * math.pi)
            motor_pulse = 1.0 if self.pump_phase < math.pi else -1.0
            self.pump_motor_lpf += (motor_pulse - self.pump_motor_lpf) * self.pump_lpf_1000_alpha
            whistle_hz = 3550.0
            self.pump_whistle_phase = (self.pump_whistle_phase + 2 * math.pi * whistle_hz / rate) % (2 * math.pi)
            pump_whistle = math.sin(self.pump_whistle_phase)

            self.pump_noise_rng ^= (self.pump_noise_rng << 13) & 0xFFFFFFFF
            self.pump_noise_rng ^= self.pump_noise_rng >> 17
            self.pump_noise_rng ^= (self.pump_noise_rng << 5) & 0xFFFFFFFF
            self.pump_noise_rng &= 0xFFFFFFFF
            white_noise = self.pump_noise_rng / 2147483647.5 - 1.0
            self.pump_noise_lpf_1500 += (white_noise - self.pump_noise_lpf_1500) * self.pump_lpf_1500_alpha
            self.pump_noise_lpf_6000 += (white_noise - self.pump_noise_lpf_6000) * self.pump_lpf_6000_alpha
            pump_flow_noise = self.pump_noise_lpf_6000 - self.pump_noise_lpf_1500

            starter_hz = 45.0 + 0.46 * min(max(rpm, 0.0), 400.0)
            self.starter_phase = (self.starter_phase + 2 * math.pi * starter_hz / rate) % (2 * math.pi)
            s = self.starter_phase
            nearest_tdc = min(angle % 180.0, 180.0 - angle % 180.0)
            compression_pulse = math.exp(-nearest_tdc / 3.0)
            starter_tone = (math.sin(s) + 0.34 * math.sin(2 * s) + 0.12 * math.sin(3 * s))
            starter_tone *= 0.72 + 0.28 * compression_pulse
            starter_tone += 0.18 * math.sin(2 * math.pi * (73 + min(rpm, 400) * 0.12) * sample_index / rate)

            pump_sound = (885 * self.pump_motor_lpf + 1200 * pump_whistle +
                          2500 * pump_flow_noise)
            effect = (0.5 * self.pump_envelope * pump_sound +
                      5900 * self.starter_envelope * starter_tone)
            if self.audio_click_remaining:
                click_t = 1.0 - self.audio_click_remaining / self.audio_click_total
                effect += 4200 * math.exp(-click_t * 24) * math.sin(self.audio_click_phase)
                self.audio_click_phase += 2 * math.pi * 1100 / rate
                self.audio_click_remaining -= 1
            mixed = exhaust + effect
            if mixed > 32767:
                mixed = 32767 + (mixed - 32767) * 0.05
            elif mixed < -32768:
                mixed = -32768 + (mixed + 32768) * 0.05
            samples[i] = max(-32768, min(32767, round(mixed)))

        self.audio_sample_index += len(samples)
        self.wav.writeframesraw(samples.tobytes())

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
            "ignition": sample.ignition_on, "pump": sample.pump_on,
            "rail_kpa": round(sample.rail_pressure_kpa, 1),
            "mode": sample.engine_mode,
            "wideband_lambda": (None if e.wideband_lambda is None
                                else round(e.wideband_lambda, 4)),
        })
        if sample.throttle is not None:
            self.frames[-1]["throttle"] = round(sample.throttle, 5)
        if sample.status.idle_bypass is not None:
            self.frames[-1].update(idle_bypass=round(sample.status.idle_bypass, 5),
                                   idle_target_rpm=sample.status.idle_target_rpm)
        if sample.air_sample is not None:
            raw, status = sample.air_sample, sample.status
            measured = decode_air_sample(raw)
            pressure = measured.manifold_kpa
            self.frames[-1].update(
                air_source=raw.source.name.lower(), map_adc=raw.load_adc,
                map_v=round(adc_voltage(raw.load_adc), 4),
                map_sensor=None if pressure is None else round(pressure, 2),
                iat_c=round(measured.temperature_k - 273.15, 2),
                air_mg=round(status.air_charge_mg, 3),
                cycle_fuel_mg=round(status.cycle_fuel_mg, 3),
                target_lambda=status.target_lambda, sensor_fault=status.sensor_fault,
                air_input_fault=measured.fault,
                overrun_cut=status.overrun_cut)
        self.pending_burn = 0
