"""Deterministic UTC clock. No wall-clock advancement, leap-second/EOP solver."""
from datetime import datetime, timedelta, timezone
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class SimulationClock:
    epoch_utc: datetime

    def __post_init__(self):
        epoch = self.epoch_utc
        if isinstance(epoch, str):
            epoch = datetime.fromisoformat(epoch.replace('Z', '+00:00'))
        if epoch.tzinfo is None or epoch.utcoffset() is None:
            raise ValueError('Simulation epoch requires a timezone')
        object.__setattr__(self, 'epoch_utc', epoch.astimezone(timezone.utc))

    def at(self, elapsed_s):
        if not math.isfinite(elapsed_s) or elapsed_s < 0:
            raise ValueError('Elapsed simulation time must be finite and nonnegative')
        return self.epoch_utc + timedelta(seconds=elapsed_s)

    def at_tick(self, tick, dt_s):
        if isinstance(tick, bool) or not isinstance(tick, int) or tick < 0 or not math.isfinite(dt_s) or dt_s <= 0:
            raise ValueError('Invalid simulation tick or timestep')
        return self.at(tick * dt_s)
