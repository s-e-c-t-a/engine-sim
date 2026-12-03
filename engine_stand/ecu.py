"""The ECU has no plant reference, initial angle, wall clock or actuator driver."""
from dataclasses import replace

from .profile import Outputs
from .cam_decoder import CamDecoder
from .reflex import Reflex
from . import strategy


class Controller:
    def __init__(self, decoder=None, *, calculate=strategy.calculate):
        self.reflex = Reflex(decoder)
        self.cam = CamDecoder()
        self.calculate = calculate
        self.command: strategy.Setpoints | None = None
        self.next_update = 0

    def step(self, t_us: int, ckp: bool, cam: bool | None = None, *,
             load: strategy.LoadSample | None = None, run_strategy: bool = True
             ) -> tuple[Outputs, strategy.Status]:
        tooth = self.reflex.decoder.observe(t_us, ckp)
        status = self.reflex.decoder.status(t_us)
        if load is not None:
            status = replace(status, load=load)
        if cam is not None:
            self.cam.observe(cam, tooth, status)
            status = replace(status, phase_d10=self.cam.cycle_angle(status.crank_d10))
        if t_us >= self.next_update:
            if run_strategy:
                self.command = self.calculate(t_us, status)
            self.next_update = t_us + strategy.UPDATE_US
        pins = self.reflex.drive(t_us, tooth, self.command, self.cam if cam is not None else None)
        status = replace(status, injector_requested_us=self.reflex.injector_requested_us,
                         injector_scheduled_us=self.reflex.injector_scheduled_us,
                         injection_limited=self.reflex.injection_limited)
        return pins, status
