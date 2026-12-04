"""Measure free coast-down, fuel cut and optional closed-loop idle recovery."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path

from ..ecu import Controller
from ..native_model import NativeEngine
from ..profile import ECU_CLOCK_HZ, US_PER_SECOND
from ..recording import Recording
from ..run import DriverInputs, Experiment, Scenario
from ..sensors import AirSource
from ..strategy import DEFAULT_IDLE_RPM, MIN_IDLE_RPM, OVERRUN_EXIT_RPM


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, required=True)
    parser.add_argument("--disable-cut", action="store_true")
    parser.add_argument("--idle-rpm", type=int, help="enable idle bypass with this speed target")
    parser.add_argument("--idle-load-nm", type=float, default=0.0,
                        help="extra load for two seconds starting at t=12 s with idle control")
    parser.add_argument("--trace", type=Path, required=True)
    parser.add_argument("--record", type=Path)
    parser.add_argument("--ecu-clock-mhz", type=int, help="run timestamped events at this ECU clock")
    args = parser.parse_args()
    timed = args.ecu_clock_mhz is not None
    clock_hz = args.ecu_clock_mhz * US_PER_SECOND if timed else ECU_CLOCK_HZ
    idle_control = args.idle_rpm is not None
    if idle_control and not MIN_IDLE_RPM <= args.idle_rpm < OVERRUN_EXIT_RPM:
        parser.error("--idle-rpm must be between 600 and 1299")
    if not 0 <= args.idle_load_nm <= 100 or (args.idle_load_nm and not idle_control):
        parser.error("--idle-load-nm requires idle control and a load from 0 to 100 N m")
    args.trace.parent.mkdir(parents=True, exist_ok=True)

    release = None
    crossing_us = {}
    cut_start = cut_end = None
    burns_in_band = 0
    peak_rpm = 0.0
    with ExitStack() as stack:
        engine = stack.enter_context(NativeEngine(args.native, 0, clock_hz=clock_hz))
        trace = stack.enter_context(args.trace.open("w", newline="", encoding="utf-8"))
        recording = stack.enter_context(Recording(args.record, engine)) if args.record else None
        ecu = Controller(enable_overrun_cut=not args.disable_cut,
                         idle_target_rpm=args.idle_rpm if idle_control else DEFAULT_IDLE_RPM,
                         timed=timed, clock_hz=clock_hz)

        def observe(signal):
            nonlocal burns_in_band
            if 4000 in crossing_us and 2000 not in crossing_us:
                burns_in_band += signal.burn.bit_count()
            if recording is not None:
                recording.observe(signal)

        duration_ms = 20000 if idle_control else 8500
        run = Experiment(Scenario(duration_ms=duration_ms, fuel_cut_ms=duration_ms,
                                  cam=True, air_source=AirSource.MAP, idle_control=idle_control),
                         ecu.step, trace, engine=engine,
                         set_idle_bypass=engine.set_idle_bypass if idle_control else None,
                         set_throttle=engine.set_throttle, observe=observe,
                         timed_ecu=ecu if timed else None)
        closed_throttle = 0.0 if idle_control else .018
        while run.remaining:
            t = engine.time_us
            if release is None and t >= 3_100_000 and engine.rpm >= 4200:
                release = t
            if release is None:
                fraction = min(1.0, max(0.0, (t - 3_000_000) / 100_000))
            else:
                fraction = max(0.0, 1.0 - (t - release) / 120_000)
            load = args.idle_load_nm if 12_000_000 <= t < 14_000_000 else 0.0
            run.step(DriverInputs(ignition_on=True, starter=t < 1_500_000,
                                  throttle=closed_throttle + (1 - closed_throttle) * fraction,
                                  load_nm=load))
            peak_rpm = max(peak_rpm, engine.rpm)
            if release is None:
                continue
            for rpm in (4000, 3000, 2000):
                if engine.rpm <= rpm:
                    crossing_us.setdefault(rpm, engine.time_us)
            if run.status.overrun_cut and cut_start is None:
                cut_start = (t, engine.rpm)
            if not run.status.overrun_cut and cut_start is not None and cut_end is None:
                cut_end = (t, engine.rpm)
        final_rpm = engine.rpm
    if release is None or len(crossing_us) != 3:
        raise RuntimeError("coast-down did not complete the 4000 to 2000 rpm interval")
    result = dict(release_us=release, crossing_us=crossing_us,
                  seconds_4000_to_2000=(crossing_us[2000] - crossing_us[4000]) / 1e6,
                  seconds_3000_to_2000=(crossing_us[2000] - crossing_us[3000]) / 1e6,
                  cut_start=cut_start, cut_end=cut_end, burns_4000_to_2000=burns_in_band,
                  peak_rpm=peak_rpm, final_rpm=final_rpm)
    print(json.dumps(result, indent=2))


if __name__ == "__main__":
    main()
