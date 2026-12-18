"""Generic constellation tracking. No operator-specific handover algorithm."""
from datetime import datetime
from math import pi
from typing import Literal, Protocol
from pydantic import Field
from marine_sat_sim.components.models import Model
from marine_sat_sim.assets.models import AssetReference, DatasetProvenance


class SatelliteObserver(Protocol):
    def observe(self, latitude, longitude, altitude, offset_ned=None, elevation_mask_rad=0., t_s=None): ...


class ConstellationMember(Model):
    satellite: AssetReference
    rank_priority: int = Field(ge=0)


class ConstellationPayload(Model):
    """Descriptor payload. Members must already exist as registered satellites."""
    constellation: AssetReference
    members: list[ConstellationMember]
    elevation_mask_rad: float = Field(default=0., ge=0, le=pi/2)
    ranking: Literal['HIGHEST_ELEVATION'] = 'HIGHEST_ELEVATION'
    handover: Literal['KEEP_WHILE_VISIBLE_ELSE_HIGHEST'] = 'KEEP_WHILE_VISIBLE_ELSE_HIGHEST'
    provenance: DatasetProvenance
    default_simulation_start_utc: datetime | None = None

    def model_post_init(self, _):
        if self.default_simulation_start_utc is not None:
            if (self.default_simulation_start_utc.tzinfo is None
                    or self.default_simulation_start_utc.utcoffset() is None):
                raise ValueError('Timezone-aware constellation simulation start required')
        if self.constellation.kind != 'ConstellationDefinition':
            raise ValueError('ConstellationDefinition identity required')
        if len(self.members) < 2:
            raise ValueError('A constellation requires at least two members')
        ids = [m.satellite.asset_id for m in self.members]
        if len(set(ids)) != len(ids):
            raise ValueError('Duplicate constellation members')
        if any(m.satellite.kind != 'SatelliteDefinition' for m in self.members):
            raise ValueError('Constellation members must be SatelliteDefinition')


class TrackDecision(Model):
    active_id: str | None
    previous_id: str | None
    event: Literal['NONE','ACQUISITION','LOSS','HANDOVER']
    visible_ids: list[str]
    ranked_ids: list[str]
    elevation_mask_rad: float
    algorithm: str
    classification: Literal['ENGINEERING_SIMULATION_NOT_SERVICE_AVAILABILITY'] = (
        'ENGINEERING_SIMULATION_NOT_SERVICE_AVAILABILITY')


class ConstellationTracker:
    """Keep the active target while it remains above the mask; otherwise pick highest elevation."""

    def __init__(self, observers: dict[str, SatelliteObserver], elevation_mask_rad=0.):
        if len(observers) < 2:
            raise ValueError('A constellation requires at least two observers')
        if not 0 <= elevation_mask_rad <= pi/2:
            raise ValueError('Elevation mask must be in [0, pi/2]')
        self.observers = observers
        self.elevation_mask_rad = float(elevation_mask_rad)
        self.active_id = None

    def update(self, latitude, longitude, altitude, offset_ned=None, t_s=None, epoch_utc: datetime | None=None):
        observations = {}
        for identity, observer in self.observers.items():
            observations[identity] = observer.observe(
                latitude, longitude, altitude, offset_ned, self.elevation_mask_rad, t_s)
        visible = [i for i, o in observations.items() if o['visible']]
        ranked = sorted(visible, key=lambda i: observations[i]['elevation_rad'], reverse=True)
        previous = self.active_id
        if previous in visible:
            event = 'NONE'
            active = previous
        elif ranked:
            active = ranked[0]
            event = 'ACQUISITION' if previous is None else 'HANDOVER'
        else:
            active = None
            event = 'LOSS' if previous is not None else 'NONE'
        self.active_id = active
        return TrackDecision(active_id=active, previous_id=previous, event=event,
            visible_ids=visible, ranked_ids=ranked, elevation_mask_rad=self.elevation_mask_rad,
            algorithm='KEEP_WHILE_VISIBLE_ELSE_HIGHEST'), observations


TRACKING_EVENT = {'NONE': 0, 'ACQUISITION': 1, 'LOSS': 2, 'HANDOVER': 3}


class ConstellationTarget:
    """Generic execution wrapper. Policy is KEEP_WHILE_VISIBLE_ELSE_HIGHEST; not operator-specific."""

    def __init__(self, observers: dict[str, SatelliteObserver], elevation_mask_rad=0.):
        self.tracker = ConstellationTracker(observers, elevation_mask_rad)
        self.observers = observers
        first = next(iter(observers.values()))
        self.epoch0_utc = getattr(first, 'epoch0_utc', None)
        self.last_decision = None
        self._cached = None

    def observe(self, latitude, longitude, altitude, offset_ned=None, elevation_mask_rad=0., t_s=None):
        elapsed = 0. if t_s is None else float(t_s)
        if self._cached is not None and self._cached[0] == elapsed:
            return dict(self._cached[1])
        decision, observations = self.tracker.update(latitude, longitude, altitude, offset_ned, t_s)
        if decision.active_id is not None:
            result = dict(observations[decision.active_id])
            active = decision.active_id
        else:
            active = max(observations, key=lambda i: observations[i]['elevation_rad'])
            result = dict(observations[active])
        result['tracking_event'] = TRACKING_EVENT[decision.event]
        result['visible_count'] = len(decision.visible_ids)
        result['candidate_count'] = len(observations)
        result['active_norad_id'] = int(result.get('norad_cat_id', 0) if decision.active_id is not None else 0)
        result['constellation_policy'] = decision.algorithm
        self.last_decision = decision
        self._cached = (elapsed, dict(result))
        return result

    def line_of_sight(self, latitude, longitude, altitude, offset_ned=None):
        result = self.observe(latitude, longitude, altitude, offset_ned, t_s=0.)
        return result['los_ned'], result['visible']
