"""The ECU has no plant reference, initial angle, wall clock or actuator driver."""
from .profile import Outputs
from .reflex import Reflex
from . import strategy


class Controller:
    def __init__(self, decoder=None, *, calculate=strategy.calculate):
        self.reflex = Reflex(decoder)
        self.calculate = calculate
        self.command: strategy.Setpoints | None = None
        self.next_update = 0

    def step(self, t_us: int, ckp: bool, *, run_strategy: bool = True
             ) -> tuple[Outputs, strategy.Status]:
        tooth = self.reflex.decoder.observe(t_us, ckp)
        status = self.reflex.decoder.status(t_us)
        if t_us >= self.next_update:
            if run_strategy:
                self.command = self.calculate(t_us, status)
            self.next_update = t_us + strategy.UPDATE_US
        return self.reflex.drive(t_us, tooth, self.command), status
