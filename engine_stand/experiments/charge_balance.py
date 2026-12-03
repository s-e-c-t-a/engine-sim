"""Hold a speed with the test brake and measure cylinder charge at each spark."""
import argparse
import csv
from dataclasses import replace
from pathlib import Path
from statistics import median

from .. import strategy
from ..air_charge import FuelModel, SpeedDensity
from ..ecu import Controller
from ..native_model import NativeEngine
from ..profile import STEP_US
from ..run import DriverInputs, Experiment, Scenario
from ..sensors import AirSource


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--native", type=Path, required=True)
    parser.add_argument("--rpm", type=int, choices=(2000, 3000, 4000), required=True)
    parser.add_argument("--throttle", type=float, required=True)
    parser.add_argument("--ve", type=float, default=strategy.BENCH_AIR_CHARGE.volumetric_efficiency)
    parser.add_argument("--trim", action="store_true", help="reproduce the former 1.65 high load trim")
    parser.add_argument("--trace", type=Path, required=True)
    args = parser.parse_args()
    if not .018 <= args.throttle <= 1:
        parser.error("--throttle must be between .018 and 1")
    trace = measure(args.native, args.rpm, args.throttle, args.trim, args.ve)
    args.trace.parent.mkdir(parents=True, exist_ok=True)
    with args.trace.open("w", newline="", encoding="utf-8") as output:
        writer = csv.DictWriter(output, fieldnames=tuple(trace[0]))
        writer.writeheader()
        writer.writerows(trace)
    for key in ("rpm", "map_kpa", "command_air_mg", "air_equivalent_mg",
                "requested_fuel_mg", "injected_port_mg", "cylinder_fuel_mg", "lambda_at_spark",
                "ivc_cylinder_kelvin", "ivc_air_equivalent_mg", "ivc_intake_net_mg"):
        values = [row[key] for row in trace if row[key] is not None]
        result = f"{median(values):.3f}" if values else "unavailable"
        print(f"{key}={result}", end=" ")
    print(f"sparks={len(trace)}")


def measure(native: Path, target_rpm: int, throttle: float, trim: bool, ve: float) -> list[dict]:
    fuel = FuelModel()
    estimator = SpeedDensity(volumetric_efficiency=ve)

    def calculate(t, status):
        cmd = strategy.calculate(t, status, estimator=estimator)
        if not trim:
            return cmd
        load_fraction = (1.0 - cmd.target_lambda) / .15
        dose = cmd.cycle_fuel_mg * (1.0 + .65 * load_fraction)
        return replace(cmd, cycle_fuel_mg=dose, injector_us=fuel.revolution_pulse_us(dose))

    ecu = Controller(calculate=calculate)
    trace = []
    torque = 0.0
    requested = [0.0] * 4
    previous_pins = 0
    with NativeEngine(native, 0) as engine:
        rpm_filtered = 0.0

        def observe(signal):
            nonlocal previous_pins
            rising = signal.pins.injectors & ~previous_pins
            previous_pins = signal.pins.injectors
            charges = engine.charge_diagnostics()
            closures = (engine.intake_closure_diagnostics()
                        if engine.time_us > 6_000_000 and any(c.air_equivalent_mg >= 0 for c in charges)
                        else None)
            for i, charge in enumerate(charges):
                if charge.air_equivalent_mg >= 0:
                    if (engine.time_us > 6_000_000 and signal.status.phase_d10 is not None
                            and charge.injected_fuel_mg >= 0):
                        air = charge.air_equivalent_mg
                        cylinder_fuel = charge.cylinder_fuel_mg
                        closure = closures[i]
                        if closure.volume_cc <= 0:
                            raise RuntimeError("compression spark without a measured intake closure")
                        trace.append(dict(
                            t_us=engine.time_us - STEP_US, cylinder=i + 1, rpm=rpm_filtered,
                            map_kpa=signal.status.load.manifold_kpa,
                            brake_nm=torque, command_air_mg=signal.status.air_charge_mg,
                            air_equivalent_mg=air, requested_fuel_mg=requested[i],
                            injected_port_mg=charge.injected_fuel_mg,
                            cylinder_fuel_mg=cylinder_fuel,
                            target_lambda=signal.status.target_lambda,
                            lambda_at_spark=air / (fuel.stoich_afr * cylinder_fuel)
                            if cylinder_fuel > 0 else None,
                            burn_started=bool(signal.burn & (1 << i)),
                            **{f"ivc_{name}": getattr(closure, name) for name, _ in closure._fields_}))
                    requested[i] = 0.0
                if rising & (1 << i):
                    requested[i] += (ecu.command.cycle_fuel_mg if signal.status.phase_d10 is not None
                                     else ecu.command.cycle_fuel_mg / 2)

        run = Experiment(Scenario(duration_ms=7500, cam=True, air_source=AirSource.MAP),
                         ecu.step, engine=engine, set_throttle=engine.set_throttle, observe=observe)
        integral = 0.0
        while run.remaining:
            t = engine.time_us
            rpm_filtered += .002 * (engine.rpm - rpm_filtered)
            if t % 10_000 == 0 and t >= 2_000_000:
                # The brake can absorb torque only. Filter cycle-speed ripple.
                error = rpm_filtered - target_rpm
                integral = max(0.0, min(160.0, integral + .003 * error))
                torque = max(0.0, min(160.0, integral + .05 * error))
            fraction = min(1.0, max(0.0, (t - 2_000_000) / 700_000))
            run.step(DriverInputs(ignition_on=True, starter=t < 1_500_000,
                                  throttle=.018 + (throttle - .018) * fraction, load_nm=torque))

    if (not trace or any(abs(row["rpm"] - target_rpm) > .05 * target_rpm for row in trace)):
        raise RuntimeError(f"could not hold {target_rpm} rpm during sampling")
    return trace


if __name__ == "__main__":
    main()
