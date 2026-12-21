"""Satellite visual catalog and renderer mapping. Science is not mutated."""
import copy
import json
import math
from pathlib import Path

import numpy as np

from marine_sat_sim.locations import resource_root
from marine_sat_sim.application.modular import (
    constellation_composition, reference_registry, resolve_tracking)
from marine_sat_sim.application.render_scene_state import (
    default_render_scene_state, state_fingerprint, to_bridge_message, validate_bridge_message)
from marine_sat_sim.application.satellite_visual_selection import (
    catalog, selected_mode, selected_visual, set_mode, set_visual)
from marine_sat_sim.assets.models import AssetReference
from marine_sat_sim.experiments.models import ExperimentDefinition, scientific_project
from marine_sat_sim.satellite.geo import GEOSatellite
from marine_sat_sim.satellite.sgp4_provider import SGP4OrbitProvider, load_tle_satellite
from marine_sat_sim.visualization.satellite_runtime import (
    GEO_ID, GEO_IDENTITY, LEO_ID, LEO_IDENTITY, LOCAL_MODE, OVERVIEW_MODE,
    display_number, handover_labels, ned_to_unreal_metres, pointing_error_label,
    renderer_cm_from_metres, resolve, resolve_mode, sky_offset_cm, visibility_label,
)
from marine_sat_sim.visualization.satellite_state import (
    attach_presentation, boresight_ned, geo_observation, geo_slot_ecef_m,
    sample_orbit_metres, scientific_pointing_error_rad,
)

ROOT = Path(__file__).resolve().parents[1]
GEO_ASSET = resource_root() / 'assets' / 'visual-satellites' / 'generic-geo-communications-unreal-v1.asset.json'
LEO_ASSET = resource_root() / 'assets' / 'visual-satellites' / 'generic-leo-communications-unreal-v1.asset.json'


def test_visual_assets_are_generic_and_not_geometry_matched():
    for path, identity, asset_id in (
        (GEO_ASSET, GEO_IDENTITY, GEO_ID),
        (LEO_ASSET, LEO_IDENTITY, LEO_ID),
    ):
        data = json.loads(path.read_text(encoding='utf-8'))
        assert data['kind'] == 'SatelliteVisualAsset'
        assert data['name'] == identity
        assert data['asset_id'] == asset_id
        assert data['provenance']['classification'] == 'VISUAL_ONLY'
        assert data['capabilities']['geometry_matched'] == 'false'
    assert set(catalog()) == {GEO_ID, LEO_ID}


def test_geo_and_leo_selection_persist_without_touching_the_fingerprint():
    experiment = ExperimentDefinition()
    before = copy.deepcopy(scientific_project(experiment.baseline.project))
    project = experiment.baseline.project
    assert set_visual(project, GEO_IDENTITY) == GEO_ID
    assert set_visual(project, LEO_IDENTITY) == LEO_ID
    assert set_mode(project, OVERVIEW_MODE) == OVERVIEW_MODE
    loaded = ExperimentDefinition.model_validate_json(experiment.model_dump_json())
    assert selected_visual(loaded.baseline.project) == LEO_ID
    assert selected_mode(loaded.baseline.project) == OVERVIEW_MODE
    assert scientific_project(loaded.baseline.project) == before
    assert resolve('not-a-satellite') == GEO_ID
    assert resolve_mode('cinema') == LOCAL_MODE


def test_renderer_scale_does_not_mutate_scientific_coordinates():
    scientific = [42164000.0, 1000.0, -20.0]
    original = list(scientific)
    rendered = renderer_cm_from_metres(scientific)
    assert scientific == original
    assert rendered[0] != scientific[0]
    assert abs(rendered[0] / scientific[0] - (20000.0 / 6378137.0)) < 1e-12


def test_geo_authoritative_position_matches_the_existing_slot():
    longitude = math.radians(42.0)
    observation = geo_observation(longitude, math.radians(36), math.radians(30), 0.0, 42164000.0)
    satellite = GEOSatellite(longitude_rad=longitude, radius_m=42164000.0)
    los, visible = satellite.line_of_sight(math.radians(36), math.radians(30), 0.0)
    assert observation['position_m'] == geo_slot_ecef_m(longitude, 42164000.0)
    assert observation['visible'] is bool(visible)
    assert np.allclose(observation['los_ned'], los)
    assert observation['frame'] == 'ECEF_NOMINAL_GEO_NOT_EPHEMERIS'
    assert observation['coverage'] == 'COVERAGE_NOT_MODELED'


def test_leo_samples_come_from_sgp4_and_repeat():
    payload = load_tle_satellite(
        reference_registry(),
        AssetReference(asset_id='satellite.iridium-105', version='1.0.0', kind='SatelliteDefinition'))
    provider = SGP4OrbitProvider.from_tle(payload.tle(), payload.orbit)
    first = sample_orbit_metres(provider, provider.epoch_utc, 12)
    second = sample_orbit_metres(provider, provider.epoch_utc, 12)
    assert first == second
    assert first['frame'] == 'ECEF_PEF_NO_POLAR_MOTION'
    assert first['classification'] == 'SCIENTIFIC_STATE_SAMPLED_VISUAL_TRAJECTORY'
    held = first['positions_m'][3]
    renderer_cm_from_metres(held)
    assert first['positions_m'][3] == held


def test_required_los_and_boresight_stay_distinct():
    observation = geo_observation(math.radians(42), math.radians(36), math.radians(30), 0.0)
    required = observation['los_ned']
    actual = boresight_ned(observation['azimuth_rad'] + 0.15, observation['elevation_rad'] - 0.05)
    assert actual != required
    error = scientific_pointing_error_rad(actual, required)
    label = pointing_error_label(error)
    assert label.startswith('POINTING ERROR ')
    assert f'{math.degrees(error):.4f}' in label
    assert pointing_error_label(None) == 'POINTING ERROR UNKNOWN'
    assert display_number(None, 'deg') == 'UNKNOWN'
    sky = sky_offset_cm(required)
    direction = ned_to_unreal_metres(required)
    assert np.allclose(np.array(sky) / np.linalg.norm(sky), np.array(direction) / np.linalg.norm(direction))
    assert visibility_label(True) == 'VISIBLE'
    assert visibility_label(False) == 'NOT_VISIBLE'
    assert visibility_label(None) == 'UNKNOWN'


def test_legacy_bridge_stays_valid_and_extension_is_optional():
    legacy = to_bridge_message(default_render_scene_state())
    validate_bridge_message(legacy)
    assert 'satellite' not in legacy
    presentation = geo_observation(math.radians(42), math.radians(36), math.radians(30), 0.0)
    presentation['space_view_mode'] = OVERVIEW_MODE
    presentation['visual_asset_id'] = GEO_ID
    state = attach_presentation(default_render_scene_state(), presentation)
    message = to_bridge_message(state)
    validate_bridge_message(message)
    assert message['scene']['visual_satellite_asset_id'] == GEO_ID
    assert message['satellite']['position_m'] == presentation['position_m']
    assert state_fingerprint(default_render_scene_state()) == state_fingerprint(state)


def test_constellation_identity_and_handover_follow_the_scientific_tracker():
    target = resolve_tracking(constellation_composition())
    target.observe(math.radians(36), math.radians(30), 0.0, t_s=0.0)
    acquired = target.last_decision
    first = handover_labels(acquired.event, acquired.active_id, acquired.previous_id)
    assert first['event'] == acquired.event == 'ACQUISITION'
    assert first['current'] == acquired.active_id
    target.observe(math.radians(36), math.radians(30), 0.0, t_s=100.0)
    decision = target.last_decision
    labels = handover_labels(decision.event, decision.active_id, decision.previous_id)
    assert labels['event'] == decision.event == 'HANDOVER'
    assert labels['current'] == decision.active_id == 'satellite.iridium-118'
    assert labels['previous'] == decision.previous_id == 'satellite.iridium-121'
    assert labels['source'] == 'SCIENTIFIC_HANDOVER_DECISION'
    members = [{'id': decision.active_id, 'selected': True}, {'id': decision.previous_id, 'selected': False}]
    assert next(item['id'] for item in members if item['selected']) == decision.active_id
