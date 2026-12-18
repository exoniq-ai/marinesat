"""Build renderer-neutral satellite state from the existing scientific models.

Unreal must not call SGP4. This module runs in Python and copies results.
"""
from datetime import timedelta
import math
import numpy as np

from marine_sat_sim.math.coordinates import geodetic_to_ecef
from marine_sat_sim.satellite.geo import GEOSatellite, az_el
from marine_sat_sim.satellite.pointing import pointing_error
from marine_sat_sim.visualization.satellite_runtime import (
    GEO_ID, LEO_ID, LOCAL_MODE, OVERVIEW_MODE, SAMPLE_LABEL, renderer_cm_from_metres,
)


def _copy3(value):
    copied = (float(value[0]), float(value[1]), float(value[2]))
    return copied


def geo_slot_ecef_m(longitude_rad, radius_m):
    """Same equatorial point GEOSatellite uses. A copy, not a new orbit model."""
    return (
        float(radius_m * math.cos(longitude_rad)),
        float(radius_m * math.sin(longitude_rad)),
        0.0,
    )


def geo_observation(longitude_rad, latitude_rad, longitude_observer_rad, altitude_m, radius_m=42164000.0):
    satellite = GEOSatellite(longitude_rad=float(longitude_rad), radius_m=float(radius_m))
    los, visible = satellite.line_of_sight(latitude_rad, longitude_observer_rad, altitude_m)
    position = geo_slot_ecef_m(satellite.longitude_rad, satellite.radius_m)
    azimuth, elevation = az_el(los)
    return dict(
        id='satellite.turksat-5b',
        orbit_model='orbit.nominal-geo',
        frame='ECEF_NOMINAL_GEO_NOT_EPHEMERIS',
        position_m=_copy3(position),
        velocity_m_s=(0.0, 0.0, 0.0),
        los_ned=_copy3(los),
        azimuth_rad=float(azimuth),
        elevation_rad=float(elevation),
        visible=bool(visible),
        visual_asset_id=GEO_ID,
        coverage='COVERAGE_NOT_MODELED',
        fidelity='NOMINAL_GEO_NOT_EPHEMERIS',
    )


def vessel_ecef_m(latitude_rad, longitude_rad, altitude_m):
    return _copy3(geodetic_to_ecef(latitude_rad, longitude_rad, altitude_m))


def boresight_ned(azimuth_rad, elevation_rad):
    """Same plant mapping as render_scene_state: Rz(az) @ Ry(el) @ +X. Not a new LOS."""
    from marine_sat_sim.math.rotations import Rz, Ry
    vector = Rz(float(azimuth_rad)) @ Ry(float(elevation_rad)) @ np.array([1.0, 0.0, 0.0])
    return _copy3(vector)


def scientific_pointing_error_rad(boresight, required_los):
    return float(pointing_error(np.array(boresight, float), np.array(required_los, float)))


def leo_state_at(provider, epoch_utc):
    """One existing SGP4/PEF sample. Frame label stays ECEF_PEF_NO_POLAR_MOTION."""
    position, velocity, meta, state = provider.ecef_pef_at(epoch_utc)
    return dict(
        frame=meta['frame'],
        teme_frame=state.frame,
        position_m=_copy3(position),
        velocity_m_s=_copy3(velocity),
        polar_motion=meta['polar_motion'],
        eop=meta['eop'],
        itrf=False,
    )


def sample_orbit_metres(provider, epoch0_utc, count=96):
    """Scientific positions only. Unreal draws the polyline and does not propagate."""
    if count < 8:
        raise ValueError('Orbit sample count too small')
    motion = float(provider._sat.no_kozai)
    period_s = (2.0 * math.pi / motion) * 60.0
    step = period_s / float(count)
    positions = []
    for index in range(count + 1):
        epoch = epoch0_utc + timedelta(seconds=step * index)
        sample = leo_state_at(provider, epoch)
        positions.append(sample['position_m'])
    return dict(
        classification=SAMPLE_LABEL,
        frame='ECEF_PEF_NO_POLAR_MOTION',
        sample_count=count + 1,
        sample_step_s=step,
        period_s=period_s,
        positions_m=positions,
        propagated_by='python_sgp4_existing_provider',
    )


def overview_cm(position_m):
    return renderer_cm_from_metres(position_m)


def attach_presentation(state, presentation):
    """Return a new state dict. The scientific row is not an argument and is not mutated."""
    copied = dict(state)
    copied['satellite_presentation'] = presentation
    return copied


def presentation_block(presentation, mode):
    block = dict(presentation)
    block['space_view_mode'] = mode
    block['visual_only'] = True
    block['geometry_matched'] = False
    if mode == LOCAL_MODE:
        block['sky'] = 'DIRECTIONAL_SKY_REPRESENTATION'
    elif mode == OVERVIEW_MODE:
        block['overview'] = 'RENDERER_SCALE_TRANSFORM'
    return block
