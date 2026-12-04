"""Run with: python3 -m engine_stand demo [--trace trace.csv]."""
import argparse
from contextlib import ExitStack, contextmanager, nullcontext
import json
import math
import os
from pathlib import Path
import signal
import subprocess
import sys
import time

from . import revs, strategy, wire
from .ecu import Controller
from .native_model import NativeEngine
from .recording import Recording
from .rtl_decoder import RtlDecoder
from .run import Experiment, Scenario, advance
from .sensors import AirSource


@contextmanager
def start_ecu(drop_reply: int | None, rtl_decoder: Path | None = None, *, rev_demo: bool = False,
              idle_target_rpm: int | None = None):
    cmd = [sys.executable, "-m", "engine_stand", "ecu", "--port", "0"]
    if rev_demo:
        cmd.append("--rev-demo")
    if idle_target_rpm is not None:
        cmd += ["--idle-rpm", str(idle_target_rpm)]
    if rtl_decoder is not None:
        cmd += ["--rtl-decoder", str(rtl_decoder)]
    if drop_reply is not None:
        cmd += ["--drop-reply", str(drop_reply)]
    # Ctrl+C at the engine debugger must not kill the ECU while paused.
    with subprocess.Popen(cmd, stdout=subprocess.PIPE, text=True, start_new_session=os.name == "posix",
                          creationflags=getattr(subprocess, "CREATE_NEW_PROCESS_GROUP", 0)) as proc:
        try:
            assert proc.stdout is not None
            greeting = proc.stdout.readline().split()
            if len(greeting) != 2 or greeting[0] != "READY":
                raise RuntimeError("could not start local ECU")
            yield int(greeting[1])
        finally:
            proc.terminate()
            try:
                proc.wait(timeout=2)
            except subprocess.TimeoutExpired:
                proc.kill()


def debugger(run: Experiment, speed: float) -> None:
    print("Paused. s [N] = step(s), run = continue (Ctrl+C to pause), speed PERCENT, q = quit",
          file=sys.stderr)
    while run.remaining:
        print(f"t={run.engine.time_us} us rpm={run.engine.rpm:.1f} CKP_sync={int(run.status.synced)}",
              file=sys.stderr)
        try:
            print("stand> ", end="", file=sys.stderr, flush=True)
            words = input().split()
        except (KeyboardInterrupt, EOFError):
            break
        if not words:
            continue
        if words == ["q"]:
            break
        try:
            if words[0] == "speed" and len(words) == 2:
                new_speed = float(words[1])
                if not math.isfinite(new_speed) or new_speed < 0:
                    raise ValueError("invalid speed")
                speed = new_speed
                continue
            if words == ["run"]:
                steps = run.remaining
            elif words[0] == "s" and len(words) <= 2:
                steps = int(words[1]) if len(words) == 2 else 1
                if steps < 1:
                    raise ValueError("step count must be positive")
            else:
                raise ValueError("expected s [N], run, speed PERCENT or q")
        except ValueError as exc:
            print(exc, file=sys.stderr)
            continue
        # Observe pause between complete UDP transactions, not halfway through one.
        paused = False

        def pause(signum, frame):
            nonlocal paused
            paused = True

        old = signal.signal(signal.SIGINT, pause)
        try:
            advance(run, steps, speed, lambda: paused)
        finally:
            signal.signal(signal.SIGINT, old)


def main(argv=None) -> int:
    parser = argparse.ArgumentParser(description="Software-only I4 engine / ECU stand")
    subs = parser.add_subparsers(dest="mode", required=True)
    ecu = subs.add_parser("ecu", help="serve one ECU session on loopback")
    ecu.add_argument("--port", type=int, default=wire.DEFAULT_PORT)
    start = subs.add_parser("demo", help="run engine + new ECU subprocess")
    engine = subs.add_parser("engine", help="run engine against a separately started ECU")
    engine.add_argument("--port", type=int, default=wire.DEFAULT_PORT)
    for sub in (ecu, start, engine):
        sub.add_argument("--rev-demo", action="store_true",
                         help="use the long native demo with idle, 2500 and 4000 rpm stages")
    for sub in (ecu, start):
        sub.add_argument("--idle-rpm", type=int, help="idle bypass target (default with idle control: 900 rpm)")
        sub.add_argument("--rtl-decoder", type=Path, metavar="LIB",
                         help="decode the test 60-2 wheel with the Verilator shared library")
        sub.add_argument("--drop-reply", type=int, metavar="SEQ", help="lose one reply to test retries")
    for sub in (start, engine):
        sub.add_argument("--idle-control", action="store_true", help="use MAP and ECU-controlled idle bypass")
        sub.add_argument("--cam", action="store_true", help="enable the synthetic cam sensor and sequential injection")
        sub.add_argument("--load-fueling", action="store_true", help="alias for --air-source map")
        sub.add_argument("--air-source", choices=("map", "maf"),
                         help="air-charge sensor; MAP implemented, MAF driver is a future extension")
        sub.add_argument("--intake-c", type=float, default=25.0, help="outside intake air temperature, Celsius")
        sub.add_argument("--quick-throttle", action="store_true", help="open the rev demo throttle in 0.5 s")
        sub.add_argument("--trace", type=Path, help="write deterministic CSV (overwrites file)")
        sub.add_argument("--native", type=Path, metavar="LIB", help="use built engine-sim-stand library")
        sub.add_argument("--record", type=Path, metavar="DIR", help="write native WAV and HTML replay")
        sub.add_argument("--speed", type=float, default=0, help="virtual speed in percent, 0 = unpaced")
        sub.add_argument("--interactive", action="store_true", help="start paused, enable stepping")
        sub.add_argument("--duration-ms", type=int)
        sub.add_argument("--starter-ms", type=int, default=1500, help="time to disconnect starter")
        sub.add_argument("--starter-delay-ms", type=int, default=0,
                         help="key-on delay before engaging the starter")
        sub.add_argument("--ignition-off-ms", type=int,
                         help="switch ignition supply off at this simulation time")
        sub.add_argument("--fuel-cut-ms", type=int, help="time to disconnect injectors")
        sub.add_argument("--phase-deg", type=float, default=0, help="initial angle, engine only")
        sub.add_argument("--load-step-nm", type=float, help="extra load from 2100 to 2700 ms")
    args = parser.parse_args(argv)
    if args.mode != "demo":
        min_port = 0 if args.mode == "ecu" else 1  # 0 = OS-assigned listen port
        if not min_port <= args.port <= 65535:
            parser.error("invalid UDP port")
    if getattr(args, "drop_reply", None) is not None and args.drop_reply < 0:
        parser.error("sequence must be nonnegative")
    idle_target = getattr(args, "idle_rpm", None)
    if idle_target is not None and not strategy.MIN_IDLE_RPM <= idle_target < strategy.OVERRUN_EXIT_RPM:
        parser.error("--idle-rpm must be between 600 and 1299")
    if args.mode == "ecu":
        calculate = revs.calculate_setpoints if args.rev_demo else strategy.calculate
        decoder_context = RtlDecoder(args.rtl_decoder) if args.rtl_decoder else nullcontext()
        with decoder_context as decoder:
            wire.serve(args.port, args.drop_reply, controller=Controller(
                decoder, calculate=calculate, idle_target_rpm=idle_target or strategy.DEFAULT_IDLE_RPM))
        return 0

    if not math.isfinite(args.speed) or args.speed < 0:
        parser.error("speed must be finite and nonnegative")
    if args.record and args.native is None:
        parser.error("--record requires --native")
    if args.rev_demo and args.native is None:
        parser.error("--rev-demo requires --native")
    if args.quick_throttle and not args.rev_demo:
        parser.error("fast throttle requires --rev-demo")
    if args.idle_control and args.rev_demo:
        parser.error("--idle-control requires the driver-operated throttle")
    if idle_target is not None and not args.idle_control:
        parser.error("--idle-rpm requires --idle-control")
    air_source = AirSource.MAP if args.idle_control or args.load_fueling or args.air_source == "map" else None
    if args.air_source == "maf":
        parser.error("MAF requires a physical sensor driver and transient intake observer; use map")
    if air_source is not None and args.native is None:
        parser.error("--air-source requires --native")
    if not math.isfinite(args.intake_c) or not 150 <= args.intake_c + 273.15 <= 500:
        parser.error("intake temperature must be between 150 and 500 K")
    if args.rev_demo:
        default_duration, default_cut = revs.DURATION_MS, revs.FUEL_CUT_MS
    elif args.idle_control:
        default_duration, default_cut = 10_000, None
    else:
        default_duration, default_cut = 5000, 3000
    duration = args.duration_ms if args.duration_ms is not None else default_duration
    cut = args.fuel_cut_ms if args.fuel_cut_ms is not None else (default_cut or duration)
    load = args.load_step_nm if args.load_step_nm is not None else (0.0 if args.rev_demo else 4.0)
    scenario = Scenario(duration, args.starter_ms, cut, args.phase_deg, load, args.rev_demo,
                        args.starter_delay_ms, args.ignition_off_ms, args.cam,
                        args.load_fueling, args.quick_throttle, air_source, args.idle_control)
    service = (start_ecu(args.drop_reply, args.rtl_decoder, rev_demo=args.rev_demo, idle_target_rpm=idle_target)
               if args.mode == "demo" else nullcontext(args.port))
    with ExitStack() as stack:
        model = stack.enter_context(NativeEngine(args.native, scenario.initial_angle)) if args.native else None
        if model is not None:
            model.set_intake_temperature(args.intake_c)
        port = stack.enter_context(service)
        link = stack.enter_context(wire.Link(port, cam=args.cam, air_source=air_source,
                                             idle_control=args.idle_control))
        trace = stack.enter_context(args.trace.open("w", encoding="utf-8", newline="")) if args.trace else None
        recording = stack.enter_context(Recording(args.record, model)) if args.record and model else None
        run = Experiment(scenario, link.step, trace, engine=model,
                         set_throttle=model.set_throttle if model and (args.rev_demo or air_source) else None,
                         set_idle_bypass=model.set_idle_bypass if args.idle_control else None,
                         observe=recording.observe if recording else None)
        wall = time.monotonic()
        if args.interactive:
            debugger(run, args.speed)
        else:
            advance(run, run.remaining, args.speed)
        elapsed = time.monotonic() - wall
        result = run.summary()
        if args.mode == "demo" and args.rtl_decoder:
            result["ckp_decoder"] = "verilator"
        if model is not None:
            result.update(backend="engine-sim", fuel_mg=model.state.fuel_mg)
    print(json.dumps(result))
    print(f"wall={elapsed:.3f}s effective={run.engine.time_us / 1e4 / max(elapsed, 1e-9):.1f}% "
          f"UDP retries={link.retries}", file=sys.stderr)
    return 0


if __name__ == "__main__":
    try:
        sys.exit(main())
    except (AttributeError, OSError, ValueError, RuntimeError) as err:
        sys.exit(f"stand: {err}")
    except KeyboardInterrupt:
        sys.exit(130)
