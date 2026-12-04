"""Hold a speed with the test brake and measure cylinder charge at each spark."""
import argparse
from contextlib import ExitStack
import csv
from dataclasses import replace
import math
from pathlib import Path
from statistics import median

from .. import strategy
from ..air_charge import FuelModel, SpeedDensity
from ..ecu import Controller
from ..native_model import NativeEngine
from ..profile import COMPRESSION_TDC, STEP_US
from ..recording import Recording
from ..reflex import CoilTimer
from ..run import DriverInputs, Experiment, Scenario
from ..sensors import AirSource


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, required=True)
    parser.add_argument("--rpm", type=int, choices=(2000, 3000, 4000), required=True)
    parser.add_argument("--throttle", type=float, required=True)
    parser.add_argument("--ve", type=float, default=strategy.BENCH_AIR_CHARGE.volumetric_efficiency)
    parser.add_argument("--trim", action="store_true", help="reproduce the former 1.65 high load trim")
    parser.add_argument("--duration-ms", type=int, default=7500)
    parser.add_argument("--window-ms", type=int, default=1500, help="sample the final interval")
    parser.add_argument("--spark-offset-deg", type=float, default=0.0, help="offset base spark advance")
    parser.add_argument("--physical-spark-deg", type=float,
                        help="diagnostic bypass: fixed spark angle from the plant crank at the held point")
    parser.add_argument("--injection-advance-deg", type=float, help="override phased start angle before TDC")
    parser.add_argument("--trace", type=Path, required=True)
    parser.add_argument("--samples", type=Path, help="write uniform samples of the held interval")
    parser.add_argument("--record", type=Path, help="write the full replay and audio")
    args = parser.parse_args()
    if not .018 <= args.throttle <= 1:
        parser.error("--throttle must be between .018 and 1")
    if not 0 < args.window_ms <= args.duration_ms - 2700:
        parser.error("the sampling window must start at or after 2700 ms")
    if not math.isfinite(args.spark_offset_deg):
        parser.error("--spark-offset-deg must be finite")
    if args.physical_spark_deg is not None and (
        not math.isfinite(args.physical_spark_deg) or args.spark_offset_deg
    ):
        parser.error("--physical-spark-deg must be finite and used without --spark-offset-deg")
    if args.injection_advance_deg is not None and not math.isfinite(args.injection_advance_deg):
        parser.error("--injection-advance-deg must be finite")
    trace = measure(args.native, args.rpm, args.throttle, args.trim, args.ve,
                    duration_ms=args.duration_ms, window_ms=args.window_ms,
                    spark_offset_deg=args.spark_offset_deg, physical_spark_deg=args.physical_spark_deg,
                    injection_advance_deg=args.injection_advance_deg,
                    samples=args.samples, record=args.record)
    args.trace.parent.mkdir(parents=True, exist_ok=True)
    with args.trace.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=tuple(trace[0]))
        writer.writeheader()
        writer.writerows(trace)
    for key in ("rpm", "map_kpa", "actual_brake_nm", "spark_advance_deg",
                "command_air_mg", "air_equivalent_mg",
                "requested_fuel_mg", "injected_port_mg", "cylinder_fuel_mg", "lambda_at_spark",
                "ivc_cylinder_kelvin", "ivc_air_equivalent_mg", "ivc_intake_net_mg"):
        values = [row[key] for row in trace if row[key] is not None]
        result = f"{median(values):.3f}" if values else "unavailable"
        print(f"{key}={result}", end=" ")
    print(f"sparks={len(trace)}")


def measure(native: Path, target_rpm: int, throttle: float, trim: bool, ve: float, *,
            duration_ms: int = 7500, window_ms: int = 1500, spark_offset_deg: float = 0.0,
            physical_spark_deg: float | None = None, injection_advance_deg: float | None = None,
            samples: Path | None = None, record: Path | None = None) -> list[dict]:
    fuel = FuelModel()
    estimator = SpeedDensity(volumetric_efficiency=ve)

    def calculate(t, status):
        cmd = strategy.calculate(t, status, estimator=estimator)
        if spark_offset_deg:
            cmd = replace(cmd, advance_deg=cmd.advance_deg + spark_offset_deg)
        if injection_advance_deg is not None:
            cmd = replace(cmd, sequential_injection_deg=injection_advance_deg)
        if not trim:
            return cmd
        load_fraction = (1.0 - cmd.target_lambda) / .15
        dose = cmd.cycle_fuel_mg * (1.0 + .65 * load_fraction)
        return replace(cmd, cycle_fuel_mg=dose, injector_us=fuel.revolution_pulse_us(dose))

    ecu = Controller(calculate=calculate)
    trace = []
    torque = 0.0
    requested = [0.0] * 4
    last_injection: list[tuple[int, float, float] | None] = [None] * 4
    previous_pins = 0
    sample_start_us = (duration_ms - window_ms) * 1000
    with ExitStack() as stack:
        engine = stack.enter_context(NativeEngine(native, 0))
        recording = stack.enter_context(Recording(record, engine)) if record is not None else None
        writer = None
        if samples is not None:
            if engine.brake_torque_nm() is None:
                raise RuntimeError("rebuild engine-sim-stand to record brake reaction torque")
            samples.parent.mkdir(parents=True, exist_ok=True)
            output = stack.enter_context(samples.open("w", newline="", encoding="utf-8"))
            writer = csv.writer(output, lineterminator="\n")
            writer.writerow(("t_us", "rpm", "filtered_rpm", "map_kpa", "manifold_kelvin",
                             "commanded_brake_nm", "actual_brake_nm", "crank_net_nm",
                             "wideband_lambda", "sensor_fault", "phase_sync", "injection_limited"))
        rpm_filtered = 0.0
        phase = engine.angle
        physical_coils = [CoilTimer() for _ in COMPRESSION_TDC]

        def exchange(t, ckp, cam, **inputs):
            pins, status = ecu.step(t, ckp, cam, **inputs)
            if physical_spark_deg is None or t < 2_700_000 or ecu.command is None:
                return pins, status
            # Plant angle is allowed solely in this diagnostic path. Fuel
            # and phase recognition still come from the normal ECU.
            actual = replace(status, rpm=round(engine.rpm), crank_d10=int(phase % 360 * 10),
                             phase_d10=int(phase % 720 * 10) if status.phase_d10 is not None else None)
            command = replace(ecu.command, advance_deg=physical_spark_deg)
            coils = sum(1 << i for i, (tdc, coil) in enumerate(zip(COMPRESSION_TDC, physical_coils))
                        if coil.drive(t, tdc, actual, command))
            return replace(pins, coils=coils), status

        def observe(signal):
            nonlocal previous_pins
            if recording is not None:
                recording.observe(signal)
            t = engine.time_us - STEP_US
            sampling = t >= sample_start_us
            load = signal.status.load
            assert load is not None
            if sampling and writer is not None:
                net_nm, *_ = engine.combustion_diagnostics()
                writer.writerow((t, engine.rpm, rpm_filtered, load.manifold_kpa,
                                 engine.state.manifold_kelvin, torque, engine.brake_torque_nm(),
                                 net_nm, engine.wideband_lambda, int(signal.status.sensor_fault),
                                 int(signal.status.phase_d10 is not None), int(signal.status.injection_limited)))
            rising = signal.pins.injectors & ~previous_pins
            previous_pins = signal.pins.injectors
            charges = engine.charge_diagnostics()
            closures = (engine.intake_closure_diagnostics()
                        if sampling and any(c.air_equivalent_mg >= 0 for c in charges)
                        else None)
            for i, charge in enumerate(charges):
                if charge.air_equivalent_mg >= 0:
                    if (closures is not None and signal.status.phase_d10 is not None
                            and charge.injected_fuel_mg >= 0):
                        air = charge.air_equivalent_mg
                        cylinder_fuel = charge.cylinder_fuel_mg
                        closure = closures[i]
                        if closure.volume_cc <= 0:
                            raise RuntimeError("compression spark without a measured intake closure")
                        angle = (COMPRESSION_TDC[i] - phase + 360) % 720 - 360
                        timers = physical_coils if physical_spark_deg is not None else ecu.reflex.coils
                        coil = timers[i]
                        injection = last_injection[i] or (None, None, None)
                        trace.append(dict(
                            t_us=t, cylinder=i + 1, rpm=rpm_filtered,
                            spark_advance_deg=angle, commanded_advance_deg=coil.advance_deg,
                            spark_error_deg=angle - coil.advance_deg, dwell_us=coil.last_dwell_us,
                            dwell_start_crank_deg=coil.start_crank_deg, dwell_start_rpm=coil.start_rpm,
                            last_ckp_edge_us=ecu.reflex.decoder.last_rise,
                            last_ckp_slot=ecu.reflex.decoder.slot, ckp_period_us=ecu.reflex.decoder.period,
                            map_kpa=load.manifold_kpa,
                            brake_nm=torque, actual_brake_nm=engine.brake_torque_nm(),
                            wideband_lambda=engine.wideband_lambda,
                            command_air_mg=signal.status.air_charge_mg,
                            air_equivalent_mg=air, requested_fuel_mg=requested[i],
                            injected_port_mg=charge.injected_fuel_mg,
                            last_injection_t_us=injection[0], injection_target_deg=injection[1],
                            injection_actual_deg=injection[2],
                            cylinder_fuel_mg=cylinder_fuel,
                            target_lambda=signal.status.target_lambda,
                            lambda_at_spark=air / (fuel.stoich_afr * cylinder_fuel)
                            if cylinder_fuel > 0 else None,
                            burn_started=bool(signal.burn & (1 << i)),
                            **{f"ivc_{field[0]}": getattr(closure, field[0])
                               for field in closure._fields_}))
                    requested[i] = 0.0
                    last_injection[i] = None
                if rising & (1 << i):
                    cmd = ecu.command
                    assert cmd is not None
                    requested[i] += (cmd.cycle_fuel_mg if signal.status.phase_d10 is not None
                                     else cmd.cycle_fuel_mg / 2)
                    timer = ecu.reflex.injectors[i]
                    assert timer.last_tdc_d10 is not None and timer.last_start_d10 is not None
                    cycle = 720 if signal.status.phase_d10 is not None else 360
                    last_injection[i] = (t, (timer.last_tdc_d10 - timer.last_start_d10) / 10,
                                         (COMPRESSION_TDC[i] - phase) % cycle)

        run = Experiment(Scenario(duration_ms=duration_ms, cam=True, air_source=AirSource.MAP),
                         exchange, engine=engine, set_throttle=engine.set_throttle, observe=observe)
        integral = 0.0
        while run.remaining:
            t = engine.time_us
            phase = engine.angle
            rpm_filtered += .002 * (engine.rpm - rpm_filtered)
            if t % 10_000 == 0 and t >= 2_000_000:
                # The brake can absorb torque only. Filter cycle-speed ripple.
                error = rpm_filtered - target_rpm
                integral = max(0.0, min(160.0, integral + .003 * error))
                torque = max(0.0, min(160.0, integral + .05 * error))
            fraction = min(1.0, max(0.0, (t - 2_000_000) / 700_000))
            run.step(DriverInputs(ignition_on=True, starter=t < 1_500_000,
                                  throttle=.018 + (throttle - .018) * fraction, load_nm=torque))

        if not trace or any(abs(row["rpm"] - target_rpm) > .05 * target_rpm for row in trace):
            raise RuntimeError(f"could not hold {target_rpm} rpm during sampling")
    return trace


if __name__ == "__main__":
    main()
