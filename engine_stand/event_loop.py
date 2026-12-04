"""Co-simulation on the ECU clock, with bounded native integration intervals."""
from bisect import bisect_right
from dataclasses import dataclass
import math

from .ecu import Controller
from .native_model import NativeEngine
from .profile import CAM_LOW_END_DEG, CAM_LOW_START_DEG, Outputs, PITCH, PRESENT, STEP_US, cam_level, crank_level
from .sensors import RawAirSample
from .strategy import Status

CKP_EDGES = tuple(turn + slot * PITCH + edge
                  for turn in (0, 360) for slot in range(PRESENT) for edge in (0, PITCH / 2))
CAM_EDGES = tuple(sorted((*CKP_EDGES, CAM_LOW_START_DEG, CAM_LOW_END_DEG)))

@dataclass(frozen=True)
class SignalEdge:
    tick: int
    ckp: bool
    cam: bool | None
    synced: bool
    phase_synced: bool
    coils: int
    injectors: int


class EventLoop:
    def __init__(self, engine: NativeEngine, ecu: Controller, *, cam: bool):
        if not ecu.timed or ecu.reflex.clock_hz != engine.clock_hz:
            raise ValueError("the plant and timed ECU must share the same clock")
        self.engine = engine
        self.ecu = ecu
        self.cam = cam
        self.last_edge: SignalEdge | None = None
        self.sensor_phase = engine.angle
        self.phase_error_deg = 0.0
        self.idle_bypass: float | None = None

    def _sensor_tick(self, angle: float, degrees_per_tick: float, tick: int, limit: int) -> int:
        marks = CAM_EDGES if self.cam else CKP_EDGES
        angle %= 720
        if degrees_per_tick > 0:
            i = bisect_right(marks, angle)
            distance = marks[i] - angle if i < len(marks) else 720 + marks[0] - angle
            delay = math.ceil(distance / degrees_per_tick)
        elif degrees_per_tick < 0:
            i = bisect_right(marks, angle)
            distance = angle - marks[i - 1] if i else angle + 720 - marks[-1]
            delay = math.floor(distance / -degrees_per_tick) + 1
        else:
            return limit
        return min(limit, tick + max(1, delay))

    def step(self, raw_air: RawAirSample | None, *, starter: bool, load_nm: float,
             ignition: bool, fuel: bool, idle: bool
             ) -> tuple[Outputs, Outputs, Status, int, tuple[SignalEdge, ...]]:
        engine, ecu = self.engine, self.ecu
        rate = engine.ticks_per_us
        start = engine.time_tick
        boundary = start + STEP_US * rate
        # A continuous first-order crank trajectory between physical samples.
        # Distribute the preceding prediction error over this interval, without
        # jumping the sensor phase or replaying sensor edges at the boundary.
        error = math.remainder(engine.angle - self.sensor_phase, 720)
        self.phase_error_deg = max(self.phase_error_deg, abs(error))
        degrees_per_tick = 6 * engine.signed_rpm / engine.clock_hz + error / (boundary - start)
        load = ecu.sensor_decoder(raw_air, t_us=engine.time_us) if raw_air is not None else None
        edges: list[SignalEdge] = []
        changes: list[tuple[int, Outputs]] = []
        tick = start
        while tick < boundary:
            angle = self.sensor_phase + (tick - start) * degrees_per_tick
            ckp, cam = crank_level(angle), cam_level(angle) if self.cam else None
            command, status = ecu.step(tick / rate, ckp, cam, load=load,
                                       idle_enabled=fuel if idle else None)
            pins = Outputs(command.coils if ignition else 0, command.injectors if fuel else 0)
            if not changes or pins != changes[-1][1]:
                changes.append((tick - start, pins))
            if (tick == start and idle and status.idle_bypass is not None
                    and status.idle_bypass != self.idle_bypass):
                engine.set_idle_bypass(status.idle_bypass)
                self.idle_bypass = status.idle_bypass
            edge = SignalEdge(tick, ckp, cam, status.synced, status.phase_d10 is not None,
                              pins.coils, pins.injectors)
            before = self.last_edge
            if (before is None
                    or (edge.ckp, edge.cam, edge.synced, edge.phase_synced, edge.coils, edge.injectors)
                    != (before.ckp, before.cam, before.synced, before.phase_synced, before.coils, before.injectors)):
                edges.append(edge)
                self.last_edge = edge

            next_tick = self._sensor_tick(angle, degrees_per_tick, tick, boundary)
            decoder = ecu.reflex.decoder
            if status.synced and decoder.slot is not None:
                # The crank estimate is capped at the next expected tooth.
                forward = decoder.limit_deg - status.crank_deg
                next_tick = ecu.reflex.next_output_tick(tick, status, ecu.command,
                                                       decoder.period, forward, next_tick)
                if decoder.last_rise is not None:
                    loss_tick = math.floor((decoder.last_rise + decoder.timeout_us) * rate) + 1
                    next_tick = min(next_tick, max(tick + 1, loss_tick))
            tick = next_tick
        burn_mask = engine.advance_timed(changes, starter, load_nm, ignition)
        self.sensor_phase = (self.sensor_phase + (boundary - start) * degrees_per_tick) % 720
        return command, pins, status, burn_mask, tuple(edges)
