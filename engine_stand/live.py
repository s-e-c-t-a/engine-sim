"""Local browser panel. Only the simulation thread owns the plant and UDP link."""
import argparse
import base64
from collections import deque
from contextlib import ExitStack
import csv
from dataclasses import asdict, replace
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from ipaddress import AddressValueError, IPv4Address
import json
from pathlib import Path
import secrets
import signal
import sys
from threading import Condition, Thread
import time
from typing import TextIO, cast

from .__main__ import start_ecu
from .ecu import Controller
from .native_model import AUDIO_HZ, NativeEngine
from .profile import ECU_CLOCK_HZ, NAME, Outputs, STEP_US, US_PER_SECOND
from .run import DriverInputs, Exchange, Experiment, Scenario, StepSignals
from .strategy import DEFAULT_IDLE_RPM, MIN_IDLE_RPM, OVERRUN_EXIT_RPM, Status
from .wire import LOOPBACK, Link
from .air_charge import decode_air_sample
from .sensors import AirSource, adc_voltage

FRAME_US = 5000
HISTORY_US = 200_000
AUDIO_CHUNK_US = 40_000
MAX_STEP_REQUEST = 20_000
ASSETS = Path(__file__).parent
MANUAL_FIELDS = {"ignition_on", "starter", "fuel", "load_nm", "throttle"}
PEDAL_OPENING = 0.08  # Repeatable blip for the native test-i4 with the default load.


class LiveRun:
    def __init__(self, engine: NativeEngine, exchange: Exchange, scenario: Scenario,
                 trace: TextIO | None, *, scripted: bool, speed: float,
                 timed_ecu: Controller | None = None, event_trace: TextIO | None = None):
        self.engine, self.trace, self.scripted = engine, trace, scripted
        self._cv = Condition()
        self._inputs = DriverInputs(throttle=0.0 if scenario.idle_control else 0.018)
        self._pedal_pressed = False
        self._speed = speed
        self._running = self._active = self._done = False
        self._steps = 0
        self._error = ""
        self._epoch = 0  # pacing changes also invalidate pending audio
        self._wall_origin: tuple[int, float] | None = None
        self._time_us = 0
        self._last = StepSignals(Outputs(), Status(False, 0, 0), 0, False, 3.0, ignition_on=False)
        self._burn = 0
        self._frame = self._make_frame()
        self._signals = deque([(0, int(engine.ckp))], maxlen=HISTORY_US // STEP_US + 2)
        self._event_writer = csv.writer(event_trace, lineterminator="\n") if event_trace is not None else None
        if self._event_writer is not None:
            self._event_writer.writerow(("tick", "clock_hz", "ckp", "cam", "sync", "phase_sync",
                                         "coils", "injectors"))
        self._audio: deque[tuple[int, str]] = deque(maxlen=4)
        self._audio_seq = 0
        self.experiment = Experiment(scenario, exchange, trace, engine=engine, observe=self._observe,
                                     set_throttle=engine.set_throttle if scenario.air_source else None,
                                     set_idle_bypass=engine.set_idle_bypass if scenario.idle_control else None,
                                     timed_ecu=timed_ecu)

    def _observe(self, signals: StepSignals) -> None:
        self._last = signals
        self._burn |= signals.burn
        if self._event_writer is not None:
            self._event_writer.writerows(
                (e.tick, self.engine.clock_hz, int(e.ckp), "" if e.cam is None else int(e.cam),
                 int(e.synced), int(e.phase_synced), e.coils, e.injectors) for e in signals.edges or ())

    def _make_frame(self) -> dict:
        sample, engine, s = self._last, self.engine, self.engine.state
        frame = dict(t=engine.time_us, rpm=round(engine.rpm, 1), angle=round(engine.angle % 720, 3),
                    map_kpa=round(s.manifold_kpa, 1), fuel_mg=round(s.fuel_mg, 2),
                    piston_mm=[round(x, 3) for x in s.piston_mm],
                    pressure_kpa=[round(x, 1) for x in s.cylinder_kpa],
                    coils=sample.pins.coils, injectors=sample.pins.injectors, burn=self._burn,
                    sync=sample.status.synced, ecu_rpm=sample.status.rpm, starter=sample.starter,
                    ignition_on=sample.ignition_on, pump=sample.pump_on,
                    rail_kpa=round(sample.rail_pressure_kpa, 1), load_nm=sample.load_nm,
                    throttle=sample.throttle, wideband_lambda=engine.wideband_lambda)
        if sample.air_sample is not None:
            raw, status = sample.air_sample, sample.status
            measured = decode_air_sample(raw)
            frame.update(air_source=raw.source.name.lower(), map_sensor=measured.manifold_kpa,
                         map_v=adc_voltage(raw.load_adc), iat_c=measured.temperature_k - 273.15,
                         air_mg=status.air_charge_mg, cycle_fuel_mg=status.cycle_fuel_mg,
                         sensor_fault=status.sensor_fault, air_input_fault=measured.fault)
            if status.idle_bypass is not None:
                frame.update(idle_bypass=status.idle_bypass, idle_target_rpm=status.idle_target_rpm,
                             overrun_cut=status.overrun_cut)
        return frame

    def _new_pace(self) -> None:
        # Caller owns _cv. No subscriptions participate in pace negotiation.
        self._epoch += 1
        self._wall_origin = None
        self._audio.clear()

    def command(self, data: object) -> None:
        if not isinstance(data, dict) or not data or data.keys() - (
                MANUAL_FIELDS | {"running", "steps", "speed", "pedal_pressed"}):
            raise ValueError("Неизвестная или пустая команда")
        manual = data.keys() & MANUAL_FIELDS
        if (manual or "pedal_pressed" in data) and self.scripted:
            raise ValueError("В автосценарии воздействия заданы заранее")
        if {"throttle", "pedal_pressed"} & data.keys() and self.experiment.air_sensor is None:
            raise ValueError("Для управления дросселем включите --air-source map")
        for key in ("ignition_on", "starter", "fuel", "running", "pedal_pressed"):
            if key in data and type(data[key]) is not bool:
                raise ValueError(f"{key}: ожидается true или false")
        for key, lo, hi in (("load_nm", 0, 100), ("speed", 1, 100), ("throttle", 0, 1)):
            if key in data and (type(data[key]) not in (int, float) or not lo <= data[key] <= hi):
                raise ValueError(f"{key}: допустимо от {lo} до {hi}")
        steps = data.get("steps", 0)
        if "steps" in data and (type(steps) is not int or not 1 <= steps <= MAX_STEP_REQUEST or "running" in data):
            raise ValueError("Некорректное число шагов или одновременный пуск времени")

        with self._cv:
            if self._done or self._error:
                raise ValueError("Прогон завершён; для нового опыта перезапустите стенд")
            if steps and (self._running or self._steps or self._active):
                raise ValueError("Шаг доступен только после остановки времени")
            if data.get("running") and self._steps:
                raise ValueError("Дождитесь окончания серии шагов")
            running, speed = data.get("running", self._running), data.get("speed", self._speed)
            if (running, speed) != (self._running, self._speed):
                self._running, self._speed = running, float(speed)
                self._new_pace()
            if "running" in data and not running:
                self._steps = 0
            if steps:
                self._steps = steps
            self._inputs = replace(self._inputs, **{key: data[key] for key in manual})
            self._pedal_pressed = (running and self._inputs.ignition_on
                                   and data.get("pedal_pressed", self._pedal_pressed))
            self._cv.notify_all()

    def snapshot(self, audio_after: int | None) -> dict:
        with self._cv:
            audible = self._running and self._speed == 100
            actual_speed = 0.0
            if self._wall_origin is not None:
                origin_us, origin_wall = self._wall_origin
                elapsed = time.monotonic() - origin_wall
                if elapsed > 0:
                    actual_speed = (self._time_us - origin_us) / 10_000 / elapsed
            return dict(profile=NAME, frame=self._frame, t_us=self._time_us,
                        clock_hz=self.engine.clock_hz if self.experiment.event_loop else None,
                        waveform=tuple(self._signals), history_us=HISTORY_US,
                        running=self._running, busy=self._active or self._steps > 0,
                        done=self._done, error=self._error, scripted=self.scripted,
                        speed=self._speed, actual_speed=round(actual_speed, 1),
                        inputs=asdict(self._inputs), pedal_available=self.experiment.air_sensor is not None,
                        audio_epoch=self._epoch, audio_hz=AUDIO_HZ,
                        audio_ready=audible, audio=tuple(block for block in self._audio
                                                         if block[0] > audio_after)
                        if audible and audio_after is not None else ())

    def run_forever(self) -> None:
        audio_epoch = -1
        next_audio_us = 0
        while True:
            with self._cv:
                # A paced step can be interrupted by pause/speed commands while waiting,
                # but once sent to ECU it always completes before the next command.
                while not self._running and not self._steps:
                    if self._frame["t"] != self._time_us:
                        self._frame = self._make_frame()
                        self._burn = 0
                    self._cv.wait()
                if self._running:
                    if self._wall_origin is None:
                        self._wall_origin = (self._time_us, time.monotonic())
                    origin_us, origin_wall = self._wall_origin
                    delay = origin_wall + (self._time_us - origin_us) / (10_000 * self._speed) - time.monotonic()
                    if delay > 0:
                        self._cv.wait(delay)
                        continue
                else:
                    self._steps -= 1
                inputs = None if self.scripted else self._inputs
                if self._pedal_pressed:
                    inputs = replace(self._inputs, throttle=max(PEDAL_OPENING, self._inputs.throttle))
                epoch = self._epoch
                self._active = True

            try:
                t = self.engine.time_us
                if epoch != audio_epoch:
                    self.engine.drain_pcm()  # discard a partial chunk from the old run/speed
                    audio_epoch, next_audio_us = epoch, t + AUDIO_CHUNK_US
                ckp = self.engine.ckp
                self.experiment.step(inputs)
                now = self.engine.time_us
                finished = self.experiment.remaining == 0
                pcm = None
                if now >= next_audio_us:
                    pcm = base64.b64encode(self.engine.drain_pcm()).decode("ascii")
                    next_audio_us += AUDIO_CHUNK_US
                if finished and self.trace is not None:
                    self.trace.flush()
            except (OSError, ValueError, RuntimeError) as exc:
                with self._cv:
                    self._active = self._running = False
                    self._steps = 0
                    self._error = str(exc)
                    self._new_pace()
                print(f"live stand: {exc}", file=sys.stderr)
                continue

            sample = self._last
            levels = int(ckp) | int(sample.status.synced) << 1 | sample.pins.coils << 2 | sample.pins.injectors << 6
            with self._cv:
                self._time_us = now
                if self.experiment.event_loop is not None:
                    for edge in sample.edges or ():
                        timed_levels = int(edge.ckp) | int(edge.synced) << 1 | edge.coils << 2 | edge.injectors << 6
                        if timed_levels != self._signals[-1][1]:
                            self._signals.append((edge.tick / self.engine.ticks_per_us, timed_levels))
                elif levels != self._signals[-1][1]:
                    self._signals.append((t, levels))
                while len(self._signals) > 1 and self._signals[1][0] <= now - HISTORY_US:
                    self._signals.popleft()
                if now % FRAME_US == 0 or (not self._running and not self._steps) or finished:
                    self._frame = self._make_frame()
                    self._burn = 0
                if finished:
                    self._done = True
                    self._running = False
                    self._steps = 0
                    self._new_pace()
                elif pcm and self._running and self._speed == 100 and epoch == self._epoch:
                    self._audio_seq += 1
                    self._audio.append((self._audio_seq, pcm))
                self._active = False


class PanelServer(ThreadingHTTPServer):
    def __init__(self, port: int, run: LiveRun, *, host: str = LOOPBACK):
        self.run = run
        self.token = secrets.token_urlsafe(24)
        self.page = (ASSETS / "live.html").read_text(encoding="utf-8").replace("__CONTROL_TOKEN__", self.token).encode()
        self.script = (ASSETS / "live.js").read_bytes()
        super().__init__((host, port), PanelHandler)
        self.allow_ipv4_host = host == "0.0.0.0"

    def accepts_host(self, header: str) -> bool:
        host, _, port = header.rpartition(":")
        if port != str(self.server_port):
            return False
        if host in (LOOPBACK, "localhost"):
            return True
        if self.allow_ipv4_host:
            try:
                IPv4Address(host)
            except AddressValueError:
                return False
            return True
        return False


class PanelHandler(BaseHTTPRequestHandler):
    def setup(self) -> None:
        self.request.settimeout(3)
        super().setup()

    def log_message(self, format: str, *args: object) -> None:
        pass  # high-rate read-only telemetry polls are not useful in the console

    @property
    def panel(self) -> PanelServer:
        return cast(PanelServer, self.server)

    def _reply(self, code: int, data: bytes, content_type: str) -> None:
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(data)))
        self.send_header("Cache-Control", "no-store")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'none'; script-src 'self'; "
                         "style-src 'unsafe-inline'; connect-src 'self'; frame-ancestors 'none'")
        self.end_headers()
        try:
            self.wfile.write(data)
        except (BrokenPipeError, ConnectionResetError):
            pass  # closing a viewer cannot cancel the simulation

    def _json(self, code: int, data: dict) -> None:
        self._reply(code, json.dumps(data, ensure_ascii=False, separators=(",", ":")).encode(),
                    "application/json; charset=utf-8")

    def do_GET(self) -> None:
        if not self.panel.accepts_host(self.headers.get("Host", "")):
            self._json(403, {"error": "Недопустимый адрес панели"})
            return
        path, _, query = self.path.partition("?")
        if path == "/":
            self._reply(200, self.panel.page, "text/html; charset=utf-8")
        elif path == "/live.js":
            self._reply(200, self.panel.script, "text/javascript; charset=utf-8")
        elif path == "/api/state":
            after = None
            if query:
                value = query.removeprefix("audio_after=")
                if value == query or not (1 <= len(value) <= 12 and value.isascii() and value.isdecimal()):
                    self._json(400, {"error": "Некорректный курсор аудио"})
                    return
                after = int(value)
            self._json(200, self.panel.run.snapshot(after))
        else:
            self._json(404, {"error": "Не найдено"})

    def do_POST(self) -> None:
        if (not self.panel.accepts_host(self.headers.get("Host", "")) or
                self.headers.get("X-Stand-Token") != self.panel.token):
            self._json(403, {"error": "Команды доступны только со страницы стенда"})
            return
        if self.path != "/api/control":
            self._json(404, {"error": "Не найдено"})
            return
        try:
            size = int(self.headers.get("Content-Length", "0"))
            if not 1 <= size <= 512 or self.headers.get_content_type() != "application/json":
                raise ValueError("Ожидается небольшая JSON-команда")
            self.panel.run.command(json.loads(self.rfile.read(size)))
        except (ValueError, TimeoutError, RecursionError) as exc:
            self._json(400, {"error": str(exc)})
        else:
            self._json(200, {"ok": True})


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Browser panel for the native engine stand")
    parser.add_argument("--native", type=Path, required=True, metavar="LIB")
    parser.add_argument("--ui-host", choices=(LOOPBACK, "0.0.0.0"), default=LOOPBACK,
                        help="HTTP bind address (use 0.0.0.0 inside WSL for IPv4 access)")
    parser.add_argument("--ui-port", type=int, default=0, help="local HTTP port; 0 chooses a free one")
    parser.add_argument("--ecu-port", type=int, help="use this local UDP ECU instead of spawning one")
    parser.add_argument("--local-ecu", action="store_true", help="run the timed ECU in the panel process")
    parser.add_argument("--ecu-clock-mhz", type=int, help="timed ECU clock frequency in MHz")
    parser.add_argument("--event-trace", type=Path, help="write timestamped sensor and pin changes as CSV")
    parser.add_argument("--cam", action="store_true", help="enable the cam sensor and phased injection")
    parser.add_argument("--scripted", action="store_true", help="use the same 5-second scenario as demo")
    parser.add_argument("--speed", type=float, default=100, help="initial virtual-time rate (1..100 percent)")
    parser.add_argument("--trace", type=Path, help="write the applied virtual-time trace (overwrites file)")
    parser.add_argument("--air-source", choices=("map",), help="enable physical MAP/IAT/TPS sensor inputs")
    parser.add_argument("--idle-control", action="store_true", help="enable the ECU-controlled idle bypass")
    parser.add_argument("--idle-rpm", type=int, help="idle target for the local ECU (default: 900 rpm)")
    args = parser.parse_args(argv)
    if not 0 <= args.ui_port <= 65535 or (args.ecu_port is not None and not 1 <= args.ecu_port <= 65535):
        parser.error("invalid port")
    if not 1 <= args.speed <= 100:
        parser.error("speed must be between 1 and 100 percent")
    if args.local_ecu and args.ecu_port is not None:
        parser.error("--local-ecu and --ecu-port are mutually exclusive")
    if not args.local_ecu and (args.ecu_clock_mhz is not None or args.event_trace is not None):
        parser.error("--ecu-clock-mhz and --event-trace require --local-ecu")
    clock_hz = (args.ecu_clock_mhz * US_PER_SECOND
                if args.ecu_clock_mhz is not None else ECU_CLOCK_HZ)
    if args.idle_control and args.scripted:
        parser.error("--idle-control requires manual driver inputs in the live panel")
    if args.idle_rpm is not None and (not args.idle_control or args.ecu_port is not None
                                    or not MIN_IDLE_RPM <= args.idle_rpm < OVERRUN_EXIT_RPM):
        parser.error("--idle-rpm requires --idle-control, a local ECU, and a target from 600 to 1299")
    scenario = Scenario(duration_ms=5000 if args.scripted else 3_600_000, cam=args.cam,
                        air_source=AirSource.MAP if args.air_source or args.idle_control else None,
                        idle_control=args.idle_control)
    with ExitStack() as stack:
        engine = stack.enter_context(NativeEngine(args.native, scenario.initial_angle, clock_hz=clock_hz))
        timed_ecu = None
        if args.local_ecu:
            timed_ecu = Controller(idle_target_rpm=args.idle_rpm or DEFAULT_IDLE_RPM,
                                   timed=True, clock_hz=clock_hz)
            ecu = timed_ecu
        else:
            port = args.ecu_port
            if port is None:
                port = stack.enter_context(start_ecu(None, idle_target_rpm=args.idle_rpm))
            ecu = stack.enter_context(Link(port, cam=scenario.cam, air_source=scenario.air_source,
                                          idle_control=scenario.idle_control))
        trace = stack.enter_context(args.trace.open("w", encoding="utf-8", newline="")) if args.trace else None
        event_trace = (stack.enter_context(args.event_trace.open("w", encoding="utf-8", newline=""))
                       if args.event_trace else None)
        run = LiveRun(engine, ecu.step, scenario, trace, scripted=args.scripted, speed=args.speed,
                      timed_ecu=timed_ecu, event_trace=event_trace)
        server = stack.enter_context(PanelServer(args.ui_port, run, host=args.ui_host))
        http = Thread(target=server.serve_forever, kwargs={"poll_interval": 0.1}, daemon=True)
        http.start()
        print(f"http://{LOOPBACK}:{server.server_port}/", flush=True)
        if server.allow_ipv4_host:
            print(f"HTTP listening on {args.ui_host}:{server.server_port}", file=sys.stderr)
        try:
            run.run_forever()
        except KeyboardInterrupt:
            return 0
        finally:
            server.shutdown()
            http.join()
    return 0


def _stop(signum, frame):
    raise KeyboardInterrupt


if __name__ == "__main__":
    signal.signal(signal.SIGTERM, _stop)
    try:
        sys.exit(main())
    except KeyboardInterrupt:
        sys.exit(0)
    except (AttributeError, OSError, ValueError, RuntimeError) as err:
        sys.exit(f"live stand: {err}")
