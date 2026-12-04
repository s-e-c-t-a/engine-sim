"""Open the throttle in .1/.5/1 s with physical MAP inputs and a defined dyno load.

Run: python3 -m engine_stand.experiments.air_load --help
Outputs are ordinary CSV/HTML/WAV; no monkey patches or hidden plant feedback.
"""
import argparse
from contextlib import ExitStack
import csv
import json
from pathlib import Path

from ..ecu import Controller
from ..__main__ import start_ecu
from ..native_model import NativeEngine
from ..profile import COMPRESSION_TDC, STEP_US
from ..recording import Recording
from ..run import DriverInputs, Experiment, Scenario
from ..sensors import AirSource
from ..strategy import TransientFuel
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
    parser.add_argument("--spark-trace", type=Path, help="write one row per compression spark")
    parser.add_argument("--record", type=Path)
    parser.add_argument("--in-process", action="store_true", help="isolate the plant without UDP")
    parser.add_argument("--enrich-cap", type=float, default=0.0,
                        help="additional dose as a fraction of base fuel, 0 disables it")
    parser.add_argument("--enrich-decay-ms", type=float, default=30.0,
                        help="time constant for the decay of the additional dose")
    args = parser.parse_args()
    if not 0 <= args.throttle <= 1 or not 0 <= args.load_nm <= 100:
        parser.error("throttle must be 0..1, load 0..100 Nm")
    if not 3000 < args.fuel_cut_ms < args.duration_ms:
        parser.error("require 3000 < fuel-cut-ms < duration-ms")
    transient = None
    if args.enrich_cap != 0:
        if not args.in_process:
            parser.error("--enrich-cap requires --in-process")
        try:
            transient = TransientFuel(max_fraction=args.enrich_cap, decay_s=args.enrich_decay_ms / 1000)
        except ValueError as exc:
            parser.error(str(exc))
    scenario = Scenario(duration_ms=args.duration_ms, fuel_cut_ms=args.fuel_cut_ms,
                        cam=args.cam, air_source=AirSource.MAP)
    minimum = float("inf")
    peak = faults = 0
    lambdas = []
    with ExitStack() as stack:
        engine = stack.enter_context(NativeEngine(args.native, 0))
        trace = stack.enter_context(args.trace.open("w", newline="", encoding="utf-8")) if args.trace else None
        sparks = stack.enter_context(args.spark_trace.open("w", newline="", encoding="utf-8")) if args.spark_trace else None
        recording = stack.enter_context(Recording(args.record, engine)) if args.record else None
        if args.in_process:
            exchange = Controller(transient_fuel=transient).step
        else:
            port = stack.enter_context(start_ecu(None))
            exchange = stack.enter_context(Link(port, cam=args.cam, air_source=AirSource.MAP)).step
        spark_writer = csv.writer(sparks, lineterminator="\n") if sparks is not None else None
        if spark_writer is not None:
            spark_writer.writerow(("t_us", "cylinder", "rpm", "spark_advance_deg", "burn_started",
                                   "air_equivalent_mg", "cylinder_fuel_mg", "injected_port_mg",
                                   "lambda_at_spark", "ivc_air_equivalent_mg",
                                   "last_injection_t_us", "last_requested_us", "last_scheduled_us",
                                   "last_injection_target_lambda", "last_transient_fuel_mg"))
        tdc = COMPRESSION_TDC
        previous_coils = previous_injectors = 0
        last_injection: list[tuple[int, int, int, float, float] | None] = [None] * len(tdc)
        phase = rpm = 0.0

        def observe(signal):
            nonlocal previous_coils, previous_injectors
            if recording is not None:
                recording.observe(signal)
            if spark_writer is None:
                return
            t = engine.time_us - STEP_US
            falling = previous_coils & ~signal.pins.coils
            rising = signal.pins.injectors & ~previous_injectors
            previous_coils, previous_injectors = signal.pins.coils, signal.pins.injectors
            if falling and t >= 2_500_000:
                charges = engine.charge_diagnostics()
                closures = engine.intake_closure_diagnostics()
                _, *spark_lambda = engine.combustion_diagnostics()
                for i, charge in enumerate(charges):
                    if charge.air_equivalent_mg < 0:
                        continue
                    advance = (tdc[i] - phase + 360) % 720 - 360
                    injection = last_injection[i] or ("", "", "", "", "")
                    spark_writer.writerow(
                        (t, i + 1, rpm, advance, int(bool(signal.burn & (1 << i))),
                         charge.air_equivalent_mg, charge.cylinder_fuel_mg,
                         charge.injected_fuel_mg if charge.injected_fuel_mg >= 0 else "",
                         spark_lambda[i], closures[i].air_equivalent_mg if closures[i].volume_cc > 0 else "",
                         *injection))
                    last_injection[i] = None
            for i in range(len(tdc)):
                if rising & (1 << i):
                    last_injection[i] = (t, signal.status.injector_requested_us,
                                         signal.status.injector_scheduled_us, signal.status.target_lambda,
                                         signal.status.transient_fuel_mg)

        run = Experiment(scenario, exchange, trace, engine=engine, set_throttle=engine.set_throttle,
                         observe=observe if recording is not None or sparks is not None else None)
        while run.remaining:
            t = engine.time_us
            if sparks is not None:
                phase, rpm = engine.angle, engine.rpm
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
                for i, cylinder_tdc in enumerate(tdc):
                    value = spark_lambda[i]
                    if value != "" and abs((engine.angle - cylinder_tdc + 360) % 720 - 360) < 90:
                        lambdas.append(value)
        result = run.summary()
    result.update(ramp_s=args.ramp_s, throttle=args.throttle, dyno_nm=args.load_nm,
                  peak_rpm=peak, minimum_rpm_after_open=minimum, sensor_fault_steps=faults,
                  ecu_transport="in-process" if args.in_process else "udp",
                  enrich_cap=args.enrich_cap, enrich_decay_ms=args.enrich_decay_ms if transient else None,
                  compression_lambda_min=min(lambdas, default=None),
                  compression_lambda_max=max(lambdas, default=None))
    if args.record:
        (args.record / "summary.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    print(json.dumps(result, allow_nan=False))


if __name__ == "__main__":
    main()
