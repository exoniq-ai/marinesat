"""Attach existing scientific satellite state to a renderer payload.

Unreal does not propagate. A failed lookup omits the satellite block rather
than inventing a position.
"""
from __future__ import annotations
import math

from marine_sat_sim.application.satellite_visual_selection import selected_mode, selected_visual
from marine_sat_sim.visualization.satellite_state import attach_presentation, geo_observation, geo_slot_ecef_m


def _satellite_component(project):
    return next((c for c in project.graph.components if c.type == 'satellite'), None)


def geo_presentation(project, row):
    component = _satellite_component(project)
    if component is None:
        return None
    orbit = str(component.parameters.get('orbit', 'GEO'))
    if orbit not in ('GEO', 'geo'):
        return None
    longitude = math.radians(float(component.parameters.get('longitude_deg', 42.0)))
    radius = float(component.parameters.get('radius', 42164000.0))
    observation = geo_observation(longitude, math.radians(36.0), math.radians(30.0), 0.0, radius)
    # The live LOS on the bridge already comes from the plant row. Keep the slot
    # position for overview, and do not replace tracking.required_los_ned.
    observation['position_m'] = geo_slot_ecef_m(longitude, radius)
    observation['visual_asset_id'] = selected_visual(project)
    observation['space_view_mode'] = selected_mode(project)
    observation['simulation_time_s'] = float(row.get('time_s', 0.0))
    if 'pointing_error_rad' in row:
        observation['pointing_error_source'] = 'simulation_row'
    else:
        observation['pointing_error_source'] = 'UNKNOWN'
    return observation


def enrich(project, state, row):
    """Copy. The simulation row is not written."""
    presentation = geo_presentation(project, row)
    if presentation is None:
        return state
    return attach_presentation(state, presentation)
