"""Time-dependent ECEF observer wrapping an SGP4 provider. GEO remains separate."""
from datetime import datetime, timedelta, timezone
from marine_sat_sim.satellite.reference import observe_ecef


class PropagatingObserver:
    """Engineering tracking geometry from SGP4 TEME via documented PEF conversion."""

    def __init__(self, provider, epoch0_utc: datetime, elevation_mask_rad=0.):
        if epoch0_utc.tzinfo is None or epoch0_utc.utcoffset() is None:
            raise ValueError('Timezone-aware orbit epoch required')
        self.provider = provider
        self.epoch0_utc = epoch0_utc.astimezone(timezone.utc)
        self.elevation_mask_rad = float(elevation_mask_rad)

    def observe(self, latitude, longitude, altitude, offset_ned=None, elevation_mask_rad=None, t_s=None):
        elapsed = 0. if t_s is None else float(t_s)
        epoch = self.epoch0_utc + timedelta(seconds=elapsed)
        r, v, meta, state = self.provider.ecef_pef_at(epoch)
        mask = self.elevation_mask_rad if elevation_mask_rad is None else elevation_mask_rad
        result = observe_ecef(r, latitude, longitude, altitude, offset_ned, mask,
            fidelity='SGP4_TEME_TO_PEF_NO_POLAR_MOTION', velocity_ecef_m_s=v)
        result.update(orbit_epoch_utc=epoch.isoformat(), orbit_frame=state.frame,
            ecef_frame=meta['frame'], teme_is_not_gcrf=True, element_type=self.provider.element_type,
            position_teme_m=state.position_m, velocity_teme_m_s=state.velocity_m_s,
            position_pef_m=tuple(float(x) for x in r), velocity_pef_m_s=tuple(float(x) for x in v),
            norad_cat_id=int(self.provider.norad_cat_id),
            seconds_from_element_epoch_s=float((epoch-self.provider.epoch_utc).total_seconds()),
            gmst_rad=float(meta['gmst_rad']))
        return result

    def line_of_sight(self, latitude, longitude, altitude, offset_ned=None):
        result = self.observe(latitude, longitude, altitude, offset_ned, t_s=0.)
        return result['los_ned'], result['visible']
