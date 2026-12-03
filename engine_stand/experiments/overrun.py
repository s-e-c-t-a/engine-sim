"""Compare free coast-down with and without ECU deceleration fuel cut."""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path

from ..ecu import Controller
from ..native_model import NativeEngine
from ..recording import Recording
from ..run import DriverInputs, Experiment, Scenario
from ..sensors import AirSource


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, required=True)
    parser.add_argument("--disable-cut", action="store_true")
    parser.add_argument("--trace", type=Path, required=True)
    parser.add_argument("--record", type=Path)
    args = parser.parse_args()
    args.trace.parent.mkdir(parents=True, exist_ok=True)

    release = None
    crossing_us = {}
    cut_start = cut_end = None
    burns_in_band = 0
    peak_rpm = 0.0
    with ExitStack() as stack:
        engine = stack.enter_context(NativeEngine(args.native, 0))
        trace = stack.enter_context(args.trace.open("w", newline="", encoding="utf-8"))
        recording = stack.enter_context(Recording(args.record, engine)) if args.record else None
        ecu = Controller(enable_overrun_cut=not args.disable_cut)

        def observe(signal):
            nonlocal burns_in_band
            if 4000 in crossing_us and 2000 not in crossing_us:
                burns_in_band += signal.burn.bit_count()
            if recording is not None:
                recording.observe(signal)

        run = Experiment(Scenario(duration_ms=8500, fuel_cut_ms=8500,
                                  cam=True, air_source=AirSource.MAP),
                         ecu.step, trace, engine=engine,
                         set_throttle=engine.set_throttle, observe=observe)
        while run.remaining:
            t = engine.time_us
            if release is None and t >= 3_100_000 and engine.rpm >= 4200:
                release = t
            if release is None:
                fraction = min(1.0, max(0.0, (t - 3_000_000) / 100_000))
            else:
                fraction = max(0.0, 1.0 - (t - release) / 120_000)
            run.step(DriverInputs(ignition_on=True, starter=t < 1_500_000,
                                  throttle=.018 + .982 * fraction, load_nm=0.0))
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
