"""Open the throttle in .1/.5/1 s with physical MAP inputs and a defined dyno load.

Run: python3 -m engine_stand.experiments.air_load --help
Outputs are ordinary CSV/HTML/WAV; no monkey patches or hidden plant feedback.
"""
import argparse
from contextlib import ExitStack
import json
from pathlib import Path

from ..ecu import Controller
from ..__main__ import start_ecu
from ..native_model import NativeEngine
from ..recording import Recording
from ..run import DriverInputs, Experiment, Scenario
from ..sensors import AirSource
from ..wire import Link


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, required=True)
    parser.add_argument("--ramp-s", type=float, choices=(.1, .5, 1.0), default=.5)
    parser.add_argument("--throttle", type=float, default=.137)
    parser.add_argument("--load-nm", type=float, default=3)
    parser.add_argument("--cam", action="store_true")
    parser.add_argument("--duration-ms", type=int, default=10_000)
    parser.add_argument("--fuel-cut-ms", type=int, default=8_000)
    parser.add_argument("--trace", type=Path)
    parser.add_argument("--record", type=Path)
    parser.add_argument("--in-process", action="store_true", help="isolate the plant without UDP")
    args = parser.parse_args()
    if not 0 <= args.throttle <= 1 or not 0 <= args.load_nm <= 100:
        parser.error("throttle must be 0..1, load 0..100 Nm")
    if not 3000 < args.fuel_cut_ms < args.duration_ms:
        parser.error("require 3000 < fuel-cut-ms < duration-ms")
    scenario = Scenario(duration_ms=args.duration_ms, fuel_cut_ms=args.fuel_cut_ms,
                        cam=args.cam, air_source=AirSource.MAP)
    minimum = float("inf")
    peak = faults = 0
    lambdas = []
    with ExitStack() as stack:
        engine = stack.enter_context(NativeEngine(args.native, 0))
        trace = stack.enter_context(args.trace.open("w", newline="", encoding="utf-8")) if args.trace else None
        recording = stack.enter_context(Recording(args.record, engine)) if args.record else None
        if args.in_process:
            exchange = Controller().step
        else:
            port = stack.enter_context(start_ecu(None))
            exchange = stack.enter_context(Link(port, cam=args.cam, air_source=AirSource.MAP)).step
        run = Experiment(scenario, exchange, trace, engine=engine,
                         set_throttle=engine.set_throttle,
                         observe=recording.observe if recording else None)
        while run.remaining:
            t = engine.time_us
            fraction = min(1.0, max(0.0, (t / 1e6 - 3) / args.ramp_s))
            run.step(DriverInputs(ignition_on=True, starter=t < 1_500_000,
                                 fuel=t < args.fuel_cut_ms * 1000,
                                 throttle=.018 + (args.throttle - .018) * fraction,
                                 load_nm=3 + (args.load_nm - 3) * fraction))
            peak = max(peak, engine.rpm)
            faults += int(run.status.sensor_fault)
            if 3_000_000 <= t < args.fuel_cut_ms * 1000:
                minimum = min(minimum, engine.rpm)
                # Engine diagnostics report every requested spark; select only
                # compression sparks by measured simulation phase for analysis.
                _, *spark_lambda = engine.combustion_diagnostics()
                for i, tdc in enumerate((0, 540, 180, 360)):
                    value = spark_lambda[i]
                    if value != "" and abs((engine.angle - tdc + 360) % 720 - 360) < 90:
                        lambdas.append(value)
        result = run.summary()
    result.update(ramp_s=args.ramp_s, throttle=args.throttle, dyno_nm=args.load_nm,
                  peak_rpm=peak, minimum_rpm_after_open=minimum, sensor_fault_steps=faults,
                  ecu_transport="in-process" if args.in_process else "udp",
                  compression_lambda_min=min(lambdas, default=None),
                  compression_lambda_max=max(lambdas, default=None))
    if args.record:
        (args.record / "summary.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
