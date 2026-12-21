"""Unreal antenna presentation. Does not touch dynamics, RF or vessel science."""
import copy
import json
import math
from pathlib import Path

import pytest

from marine_sat_sim.locations import resource_root
from marine_sat_sim.application.antenna_visual_selection import (
    catalog, radome_visible, selected_visual, set_radome, set_visual)
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.render_scene_state import default_render_scene_state, to_bridge_message
from marine_sat_sim.application.vessel_visual_selection import project_render_state
from marine_sat_sim.application.visual_catalog import production_visuals
from marine_sat_sim.experiments.models import ExperimentDefinition, scientific_project
from marine_sat_sim.visualization.antenna_geometry import rotating_clearance_cm
from marine_sat_sim.visualization.antenna_runtime import (
    IDS, LEGACY_ID, NEW_ID, AntennaVisualManager, resolve, stage_degrees)
from marine_sat_sim.visualization.vessel_runtime import IDS as VESSELS

ROOT = Path(__file__).resolve().parents[1]
ASSET = resource_root() / 'assets' / 'visual-antennas' / 'generic-maritime-stabilized-vsat-unreal-v1.asset.json'


class Backend:
    def __init__(self):
        self.loads = 0
        self.activations = []
        self.mounts = []
        self.poses = []
        self.radomes = []

    def prepare(self):
        self.loads += 1

    def activate(self, asset_id):
        self.activations.append(asset_id)

    def mount(self, vessel):
        self.mounts.append(vessel)

    def pose(self, **stages):
        self.poses.append(stages)

    def radome(self, visible):
        self.radomes.append(visible)


def message(**updates):
    state = default_render_scene_state()
    state.update(visual_antenna_id=NEW_ID, visual_vessel_id=VESSELS[2], radome_visible=False,
                 antenna_azimuth_rad=0.4, antenna_elevation_rad=0.2,
                 vessel_position_ned=(3., 4., 1.), vessel_orientation_rad=(0.05, 0.1, 0.2))
    state.update(updates)
    payload = to_bridge_message(state)
    return payload


def test_asset_file_is_visual_only_and_qt_production_antenna_unchanged():
    data = json.loads(ASSET.read_text(encoding='utf-8'))
    assert data['kind'] == 'AntennaVisualAsset'
    assert data['asset_id'] == NEW_ID
    assert data['name'] == 'GENERIC_MARITIME_STABILIZED_VSAT_UNREAL_VISUAL_V1'
    assert data['provenance']['classification'] == 'VISUAL_ONLY'
    assert production_visuals()['antenna'].visual_asset_id == LEGACY_ID
    assert set(catalog()) == set(IDS)


def test_save_load_and_scientific_fingerprint_ignore_presentation():
    experiment = ExperimentDefinition()
    before = copy.deepcopy(scientific_project(experiment.baseline.project))
    project = experiment.baseline.project
    set_visual(project, NEW_ID)
    set_radome(project, False)
    loaded = ExperimentDefinition.model_validate_json(experiment.model_dump_json())
    assert selected_visual(loaded.baseline.project) == NEW_ID
    assert radome_visible(loaded.baseline.project) is False
    assert scientific_project(loaded.baseline.project) == before


def test_legacy_project_and_invalid_id_fall_back_without_rewriting_storage():
    experiment = ExperimentDefinition()
    raw = experiment.model_dump()
    raw['baseline']['project']['display'].pop('unreal_visual_antenna_asset_id', None)
    loaded = ExperimentDefinition.model_validate(raw)
    original = loaded.model_dump()
    assert selected_visual(loaded.baseline.project) == LEGACY_ID
    assert loaded.model_dump() == original
    assert resolve('not-an-antenna') == LEGACY_ID
    assert resolve(None) == LEGACY_ID
    with pytest.raises(ValueError):
        set_radome(new_project(), 'opaque')


def test_stage_mapping_is_independent_of_vessel_pose_and_desired_los():
    assert stage_degrees(40, 25)['AZIMUTH_STAGE']['yaw_deg'] == 40
    assert stage_degrees(40, 25)['ELEVATION_STAGE']['pitch_deg'] == 25
    assert stage_degrees(40, 0)['ELEVATION_STAGE']['pitch_deg'] == 0
    assert stage_degrees(0, 25)['AZIMUTH_STAGE']['yaw_deg'] == 0
    backend = Backend()
    manager = AntennaVisualManager(backend)
    payload = message()
    original = copy.deepcopy(payload)
    manager.apply(payload)
    assert payload == original
    assert backend.poses[-1]['AZIMUTH_STAGE']['yaw_deg'] == pytest.approx(math.degrees(0.4))
    assert backend.poses[-1]['ELEVATION_STAGE']['pitch_deg'] == pytest.approx(math.degrees(0.2))
    payload['vessel']['yaw_deg'] = 80
    payload['tracking']['required_los_ned'] = [0, 1, 0]
    manager.apply(payload)
    assert backend.poses[-1] == backend.poses[-2]
    assert manager.switch_count == 1
    assert backend.loads == 1


def test_repeated_selection_does_not_reload_and_legacy_bridge_still_applies():
    backend = Backend()
    manager = AntennaVisualManager(backend)
    payload = message()
    manager.apply(payload)
    manager.apply(payload)
    assert backend.activations == [NEW_ID]
    payload['scene'].pop('visual_antenna_asset_id')
    assert manager.apply(payload) == LEGACY_ID
    assert backend.activations == [NEW_ID, LEGACY_ID]
    assert 'azimuth_rad' in payload['antenna']


def test_radome_and_vessel_selection_persist_through_the_existing_bridge():
    project = new_project()
    set_visual(project, NEW_ID)
    set_radome(project, True)
    row = dict(time_s=1.0, vessel_surge_m=1, vessel_sway_m=2, vessel_heave_m=0.3,
               vessel_roll_rad=0.08, vessel_pitch_rad=-0.04, vessel_yaw_rad=0.5,
               antenna_azimuth_rad=0.7, antenna_elevation_rad=0.35,
               target_azimuth_rad=1.2, target_elevation_rad=0.9)
    state = project_render_state(project, row)
    payload = to_bridge_message(state)
    assert payload['antenna']['drives'] == 'actual_plant'
    assert payload['scene']['visual_antenna_asset_id'] == NEW_ID
    assert payload['scene']['radome_visible'] is True
    assert payload['scene']['visual_vessel_asset_id'].endswith('v1') or payload['scene']['visual_vessel_asset_id']
    backend = Backend()
    AntennaVisualManager(backend).apply(payload)
    assert backend.radomes == [True]
    assert backend.mounts == [payload['scene']['visual_vessel_asset_id']]
    assert row['antenna_azimuth_rad'] == 0.7


def test_nonfinite_actual_angle_does_not_pose():
    backend = Backend()
    manager = AntennaVisualManager(backend)
    payload = message()
    payload['antenna']['azimuth_rad'] = math.nan
    with pytest.raises(ValueError):
        manager.apply(payload)
    assert backend.poses == []


def test_rotating_hardware_fits_inside_opaque_radome():
    report = rotating_clearance_cm()
    assert report['inside']
    assert report['worst_cm'] < report['radome_radius_cm'] - 1
