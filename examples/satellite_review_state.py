"""Build the five review payloads from existing scientific state. Unreal only reads the file."""
import csv
import json
import math
from datetime import datetime
from pathlib import Path

import numpy as np

from marine_sat_sim.application.modular import (
    constellation_composition, reference_registry, resolve_tracking)
from marine_sat_sim.application.render_scene_state import (
    default_render_scene_state, to_bridge_message, validate_bridge_message)
from marine_sat_sim.assets.models import AssetReference
from marine_sat_sim.math.coordinates import ecef_to_ned_rotation
from marine_sat_sim.satellite.geo import GEOSatellite
from marine_sat_sim.satellite.moving import PropagatingObserver
from marine_sat_sim.satellite.sgp4_provider import SGP4OrbitProvider, load_tle_satellite, parse_tle_catalog
from marine_sat_sim.assets.models import DatasetProvenance
from marine_sat_sim.visualization.satellite_runtime import (
    GEO_ID, LEO_ID, LOCAL_MODE, OVERVIEW_MODE, handover_labels,
)
from marine_sat_sim.visualization.satellite_state import (
    attach_presentation, boresight_ned, geo_observation, geo_slot_ecef_m,
    sample_orbit_metres, scientific_pointing_error_rad, vessel_ecef_m,
)

ROOT = Path(__file__).resolve().parents[1]
GEO_RESULTS = ROOT / 'outputs' / 'geo_tracking' / 'experiments' / 'cd0c98ab-e01e-4743-bd0b-91953619444d' / 'runs' / '560d47e0-0a00-4f93-853f-0278c1a8f79e' / 'payload' / 'RUN-20260914-125249-983804ec' / 'results.csv'
TURKSAT = ROOT / 'src' / 'marine_sat_sim' / 'resources' / 'assets' / 'geo-reference' / 'turksat-5b.json'
TLE = ROOT / 'src' / 'marine_sat_sim' / 'resources' / 'assets' / 'orbit-sgp4' / 'iridium-next.tle.txt'
# Existing synthetic scenario geodetic origin. Not inferred from Unreal.
OBSERVER = (math.radians(36.0), math.radians(30.0), 0.0)


def historical_geo_row():
    best = None
    with GEO_RESULTS.open(newline='', encoding='utf-8') as handle:
        for row in csv.DictReader(handle):
            error = float(row['pointing_error_rad'])
            if best is None or error > best[0]:
                best = (error, row)
    return best[1]


def _message(base_row, presentation, mode, asset):
    state = default_render_scene_state()
    state.update(
        simulation_time_s=float(base_row.get('time_s', 0.0)),
        vessel_position_ned=(
            float(base_row.get('vessel_surge_m', 0.0)),
            float(base_row.get('vessel_sway_m', 0.0)),
            float(base_row.get('vessel_heave_m', 0.0)),
        ),
        vessel_orientation_rad=(
            float(base_row.get('vessel_roll_rad', 0.0)),
            float(base_row.get('vessel_pitch_rad', 0.0)),
            float(base_row.get('vessel_yaw_rad', 0.0)),
        ),
        antenna_azimuth_rad=float(base_row['antenna_azimuth_rad']),
        antenna_elevation_rad=float(base_row['antenna_elevation_rad']),
        required_los_ned=tuple(presentation['los_ned']),
        actual_boresight_ned=tuple(base_row['actual_boresight_ned']),
        pointing_error_rad=float(base_row['pointing_error_rad']),
        visual_vessel_id='visual.vessel.generic-high-detail-offshore-unreal-v3',
        visual_antenna_id='visual.antenna.generic-maritime-stabilized-vsat-unreal-v1',
        radome_visible=False,
        orbit_mode=presentation.get('orbit_model', 'GEO'),
    )
    block = dict(presentation)
    block['space_view_mode'] = mode
    block['visual_asset_id'] = asset
    message = to_bridge_message(attach_presentation(state, block))
    validate_bridge_message(message)
    return message


def _assert_los_matches_position(position_m, los_ned):
    """Renderer positions must be the same vectors the scientific LOS used."""
    ground = vessel_ecef_m(*OBSERVER)
    delta = np.array(position_m, float) - np.array(ground, float)
    ned = ecef_to_ned_rotation(*OBSERVER[:2]) @ delta
    unit = ned / np.linalg.norm(ned)
    agreement = float(np.dot(unit, np.array(los_ned, float)))
    if agreement < 0.999:
        raise RuntimeError('Authoritative LOS does not match the rendered ECEF position')


def build_payloads():
    turksat = json.loads(TURKSAT.read_text(encoding='utf-8'))
    longitude = math.radians(float(turksat['longitude_deg']))
    radius = float(turksat['radius_m'])
    recorded = historical_geo_row()
    geo = geo_observation(longitude, *OBSERVER, radius_m=radius)
    _assert_los_matches_position(geo['position_m'], geo['los_ned'])
    recorded_los = (
        float(recorded['satellite_los_north']),
        float(recorded['satellite_los_east']),
        float(recorded['satellite_los_down']),
    )
    actual = boresight_ned(float(recorded['antenna_azimuth_rad']), float(recorded['antenna_elevation_rad']))
    scientific_error = float(recorded['pointing_error_rad'])
    recomputed = scientific_pointing_error_rad(actual, recorded_los)
    row = dict(recorded)
    row['actual_boresight_ned'] = actual
    row['pointing_error_rad'] = scientific_error
    geo_local = dict(geo)
    geo_local['los_ned'] = recorded_los
    geo_local['visible'] = recorded['satellite_visible'] == 'True'
    geo_local['id'] = 'satellite.turksat-5b'
    geo_local['position_m'] = geo_slot_ecef_m(longitude, radius)
    geo_local['vessel_position_m'] = vessel_ecef_m(*OBSERVER)
    geo_local['coverage'] = 'COVERAGE_NOT_MODELED'
    geo_local['pointing_error_source'] = 'historical_results_csv'
    geo_local['pointing_error_recomputed_rad'] = recomputed
    local = _message(row, geo_local, LOCAL_MODE, GEO_ID)
    overview = _message(row, geo_local, OVERVIEW_MODE, GEO_ID)

    payload = load_tle_satellite(
        reference_registry(),
        AssetReference(asset_id='satellite.iridium-105', version='1.0.0', kind='SatelliteDefinition'))
    provider = SGP4OrbitProvider.from_tle(payload.tle(), payload.orbit)
    observer = PropagatingObserver(provider, provider.epoch_utc)
    observed = observer.observe(*OBSERVER, t_s=0.0)
    samples = sample_orbit_metres(provider, provider.epoch_utc, 64)
    leo = dict(
        id='satellite.iridium-105',
        orbit_model=payload.orbit.asset_id,
        frame=observed['ecef_frame'],
        position_m=tuple(float(x) for x in observed['position_pef_m']),
        velocity_m_s=tuple(float(x) for x in observed['velocity_pef_m_s']),
        los_ned=tuple(float(x) for x in observed['los_ned']),
        visible=bool(observed['visible']),
        vessel_position_m=vessel_ecef_m(*OBSERVER),
        orbit_positions_m=samples['positions_m'],
        orbit_sample_step_s=samples['sample_step_s'],
        orbit_classification=samples['classification'],
        coverage='COVERAGE_NOT_MODELED',
        itrf=False,
        polar_motion='NOT_MODELED',
    )

    target = resolve_tracking(constellation_composition())
    target.observe(*OBSERVER, t_s=0.0)
    observed_constellation = target.observe(*OBSERVER, t_s=100.0)
    decision = target.last_decision
    labels = handover_labels(decision.event, decision.active_id, decision.previous_id)
    active_norad = str(int(observed_constellation['active_norad_id']))
    # Same absolute epoch the scientific LOS used. Not another satellite's element epoch.
    epoch = datetime.fromisoformat(observed_constellation['orbit_epoch_utc'])
    selected_position = tuple(float(x) for x in observed_constellation['position_pef_m'])
    provenance = DatasetProvenance(
        classification='PUBLISHED_MODEL', source='archived Space-Track Iridium NEXT TLE')
    members = []
    selected_provider = None
    for tle in parse_tle_catalog(TLE.read_text(encoding='ascii'), provenance):
        member_provider = SGP4OrbitProvider.from_tle(tle, payload.orbit)
        position, _velocity, _meta, _state = member_provider.ecef_pef_at(epoch)
        copied = tuple(float(x) for x in position)
        norad = tle.line1.split()[1][:5]
        selected = norad == active_norad
        members.append(dict(id=tle.name.strip(), norad=norad, position_m=copied,
                            selected=selected, visual='LIGHTWEIGHT_MARKER' if not selected else 'FULL_LEO_MESH'))
        if selected:
            selected_provider = member_provider
    if selected_provider is None:
        raise RuntimeError('Selected scientific satellite was not in the archived TLE catalog')
    _assert_los_matches_position(selected_position, observed_constellation['los_ned'])
    selected_samples = sample_orbit_metres(selected_provider, epoch, 64)
    first = np.array(selected_samples['positions_m'][0], float)
    if float(np.linalg.norm(first - np.array(selected_position, float))) > 1.0:
        raise RuntimeError('Orbit sample does not pass through the scientific position')
    leo_visible = dict(leo)
    leo_visible.update(
        id=labels['current'],
        current_id=labels['current'],
        previous_id=labels['previous'],
        handover_event=labels['event'],
        position_m=selected_position,
        velocity_m_s=tuple(float(x) for x in observed_constellation['velocity_pef_m_s']),
        los_ned=tuple(float(x) for x in observed_constellation['los_ned']),
        visible=bool(observed_constellation['visible']),
        frame=observed_constellation['ecef_frame'],
        orbit_positions_m=selected_samples['positions_m'],
        orbit_sample_step_s=selected_samples['sample_step_s'],
        orbit_classification=selected_samples['classification'],
    )
    leo_row = dict(row)
    leo_row['time_s'] = 100.0
    leo_row['antenna_azimuth_rad'] = float(observed_constellation['azimuth_rad'])
    leo_row['antenna_elevation_rad'] = float(observed_constellation['elevation_rad'])
    leo_row['actual_boresight_ned'] = boresight_ned(leo_row['antenna_azimuth_rad'], leo_row['antenna_elevation_rad'])
    leo_row['pointing_error_rad'] = scientific_pointing_error_rad(leo_row['actual_boresight_ned'], leo_visible['los_ned'])
    leo_overview = _message(leo_row, leo_visible, OVERVIEW_MODE, LEO_ID)
    constellation = dict(leo)
    constellation.update(
        id=labels['current'],
        current_id=labels['current'],
        previous_id=labels['previous'],
        handover_event=labels['event'],
        members=members,
        position_m=selected_position,
        visible=bool(observed_constellation['visible']),
        los_ned=tuple(float(x) for x in observed_constellation['los_ned']),
        frame=observed_constellation['ecef_frame'],
        coverage='COVERAGE_NOT_MODELED',
    )
    constellation_message = _message(leo_row, constellation, OVERVIEW_MODE, LEO_ID)
    return dict(
        los_agreement_rad=float(np.linalg.norm(np.array(recorded_los) - np.array(geo['los_ned']))),
        scientific_pointing_error_rad=scientific_error,
        recomputed_pointing_error_rad=recomputed,
        local_geo=local,
        geo_overview=overview,
        leo_overview=leo_overview,
        constellation=constellation_message,
        handover=labels,
    )


def _jsonable(value):
    if isinstance(value, dict):
        return {str(key): _jsonable(item) for key, item in value.items()}
    if isinstance(value, (list, tuple)):
        return [_jsonable(item) for item in value]
    if isinstance(value, float):
        return float(value)
    return value


if __name__ == '__main__':
    destination = Path(r'D:\MarineSat_Unreal\Cache\Temp\satellite_review_state.json')
    destination.parent.mkdir(parents=True, exist_ok=True)
    destination.write_text(json.dumps(_jsonable(build_payloads())), encoding='utf-8')
    print(destination)
