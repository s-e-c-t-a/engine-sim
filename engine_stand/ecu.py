"""The ECU has no plant reference, initial angle, wall clock or actuator driver."""
from dataclasses import replace

from .profile import ECU_CLOCK_HZ, Outputs, STEP_US, ecu_ticks_per_us
from .cam_decoder import CamDecoder
from .reflex import Decoder, Reflex
from . import strategy
from .air_charge import decode_air_sample
from .sensors import RawAirSample


class Controller:
    def __init__(self, decoder=None, *, calculate=strategy.calculate,
                 sensor_decoder=decode_air_sample, enable_overrun_cut=True,
                 idle_target_rpm=strategy.DEFAULT_IDLE_RPM,
                 transient_fuel: strategy.TransientFuel | None = None,
                 clock_hz: int = ECU_CLOCK_HZ, timed: bool = False):
        if timed and decoder is None:
            decoder = Decoder(edge_slack_us=1 / ecu_ticks_per_us(clock_hz))
        if timed and not isinstance(decoder, Decoder):
            raise ValueError("the timed ECU requires the timestamped Python decoder")
        self.reflex = Reflex(decoder, injector_sample_us=None if timed else STEP_US, clock_hz=clock_hz)
        self.timed = timed
        self.cam = CamDecoder()
        self.calculate = calculate
        self.sensor_decoder = sensor_decoder
        self.enable_overrun_cut = enable_overrun_cut
        self.overrun_cut = False
        self.idle = strategy.IdleControl(idle_target_rpm)
        self.transient_fuel = transient_fuel
        self.command: strategy.Setpoints | None = None
        self.next_update = 0

    def step(self, t_us: float, ckp: bool, cam: bool | None = None, *,
             load: strategy.LoadSample | None = None, sensors: RawAirSample | None = None,
             run_strategy: bool = True, idle_enabled: bool | None = None
             ) -> tuple[Outputs, strategy.Status]:
        tooth = self.reflex.decoder.observe(t_us, ckp)
        status = (self.reflex.decoder.status(t_us, precise=True) if self.timed
                  else self.reflex.decoder.status(t_us))
        if sensors is not None:
            if load is not None:
                raise ValueError("provide sensor ADC codes or legacy load, not both")
            load = self.sensor_decoder(sensors, t_us=t_us)
        if load is not None:
            status = replace(status, load=load)
        if cam is not None:
            self.cam.observe(cam, tooth, status)
            status = replace(status, phase_d10=self.cam.cycle_angle(status.crank_d10))
        if t_us >= self.next_update:
            if run_strategy:
                self.command = self.calculate(t_us, status)
                self.overrun_cut = self.enable_overrun_cut and strategy.overrun_cut(
                    status, self.overrun_cut)
                if self.overrun_cut:
                    self.command = replace(self.command, injector_us=0, cycle_fuel_mg=0.0,
                                           target_lambda=0.0, transient_fuel_mg=0.0)
                if self.transient_fuel is not None:
                    self.command = self.transient_fuel.apply(t_us, status, self.command)
            if idle_enabled is not None:
                self.idle.update(status, enabled=idle_enabled, cut=self.overrun_cut)
            self.next_update = t_us + strategy.UPDATE_US
        pins = self.reflex.drive(t_us, status, self.command)
        status = replace(status, injector_requested_us=self.reflex.injector_requested_us,
                         injector_scheduled_us=self.reflex.injector_scheduled_us,
                         injection_limited=self.reflex.injection_limited)
        if self.command is not None:
            status = replace(status, air_charge_mg=self.command.air_charge_mg,
                             cycle_fuel_mg=self.command.cycle_fuel_mg,
                             target_lambda=self.command.target_lambda,
                             sensor_fault=self.command.sensor_fault,
                             transient_fuel_mg=self.command.transient_fuel_mg,
                             overrun_cut=self.overrun_cut and status.synced)
        if idle_enabled is not None:
            status = replace(status, idle_bypass=self.idle.opening if idle_enabled else 0.0,
                             idle_target_rpm=self.idle.target_rpm)
        return pins, status
