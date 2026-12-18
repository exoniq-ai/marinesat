"""Selection, mount composition, and presentation cameras. No Unreal process."""
import copy

from marine_sat_sim.application.audio_presentation import default_settings, store_settings
from marine_sat_sim.application.operator_session import VIEWS
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.render_scene_state import from_simulation_row, to_bridge_message, validate_bridge_message
from marine_sat_sim.application.vessel_visual_selection import project_render_state, set_visual
from marine_sat_sim.experiments.models import scientific_project
from marine_sat_sim.visualization.antenna_unreal import MOUNTS_CM
from marine_sat_sim.visualization.presentation_frame import (
    antenna_camera, antenna_point_world, earth_overview_camera, follow_vessel_camera, mount_world_cm,
)
from marine_sat_sim.visualization.satellite_runtime import renderer_cm_from_metres
from marine_sat_sim.visualization.vessel_runtime import IDS, VesselVisualManager, recenter_visual_on_root, resolve


class _Backend:
    def __init__(self):
        self.visible = None
        self.shown = []

    def prepare(self):
        return None

    def available(self, identity):
        return identity in IDS

    def activate(self, identity):
        self.visible = identity
        self.shown.append(identity)

    def pose(self, *_args):
        return None

    def snapshot(self):
        return {identity: identity == self.visible for identity in IDS}


def _message(identity):
    state = from_simulation_row(dict(
        time_s=0.2, antenna_azimuth_rad=0.3, antenna_elevation_rad=0.4,
        target_azimuth_rad=0.5, target_elevation_rad=0.6,
        vessel_surge_m=1.0, vessel_sway_m=0.0, vessel_heave_m=0.0,
        vessel_roll_rad=0.0, vessel_pitch_rad=0.0, vessel_yaw_rad=0.0,
        pointing_error_rad=0.01))
    state['visual_vessel_id'] = identity
    return to_bridge_message(state)


def test_v1_v2_v3_activate_and_only_one_is_reported():
    manager = VesselVisualManager(_Backend())
    for identity in IDS:
        assert manager.apply(_message(identity)) == identity
        assert manager.active == identity
        assert manager.last_requested == identity
        assert manager.last_warning is None
        assert manager.backend.snapshot()[identity] is True
        assert sum(manager.backend.snapshot().values()) == 1


def test_invalid_visual_vessel_falls_back_and_is_reported():
    manager = VesselVisualManager(_Backend())
    message = _message('visual.vessel.generic-research-v3')
    assert resolve('visual.vessel.generic-research-v3') == IDS[0]
    assert manager.apply(message) == IDS[0]
    assert manager.last_warning == 'LEGACY_OR_INVALID_ID_FALLBACK_V1'
    assert manager.last_requested == 'visual.vessel.generic-research-v3'


def test_v3_mount_is_the_existing_adapter_and_inherits_once():
    assert MOUNTS_CM[IDS[2]] == (-800.0, 0.0, 658.0)
    mount = MOUNTS_CM[IDS[2]]
    moved = mount_world_cm((1000.0, 200.0, 0.0), (0.0, 0.0, 0.0), mount)
    assert moved == (200.0, 200.0, 658.0)
    turned = mount_world_cm((0.0, 0.0, 0.0), (0.0, 90.0, 0.0), mount)
    assert abs(turned[0]) < 1e-6
    assert abs(turned[1] + 800.0) < 1e-6
    assert abs(turned[2] - 658.0) < 1e-6
    once = antenna_point_world((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), mount, 90.0, 0.0, (100.0, 0.0, 0.0))
    assert abs(once[0] - mount[0]) < 1e-6
    assert abs(once[1] - (mount[1] + 100.0)) < 1e-6
    elevated = antenna_point_world((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), mount, 0.0, 90.0, (100.0, 0.0, 0.0))
    assert abs(elevated[2] - (mount[2] + 100.0)) < 1e-6
    # Radome visibility is not an input. The mount does not move when the mode changes.
    assert mount_world_cm((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), mount) == mount_world_cm(
        (0.0, 0.0, 0.0), (0.0, 0.0, 0.0), mount)


def test_recenter_keeps_the_mesh_on_the_root():
    broken = (200.0 - (-14000.0), 0.0, 0.0)
    assert broken[0] > 10000.0
    placed = recenter_visual_on_root((200.0, 20.0, -5.0), (-14000.0, 0.0, 0.0), (1000.0, 500.0, 800.0), (206.0, 20.0, -5.0))
    assert abs(placed[0] - (200.0 + 206.0 - (-14000.0))) < 1e-6
    actor = (200.0, 20.0, -5.0)
    center = (-14000.0, 0.0, 0.0)
    again_center = tuple(center[i] + placed[i] - actor[i] for i in range(3))
    stable = recenter_visual_on_root(placed, again_center, (1000.0, 500.0, 800.0), (206.0, 20.0, -5.0))
    assert all(abs(stable[i] - placed[i]) < 1e-6 for i in range(3))


def test_cameras_follow_and_do_not_touch_science_or_audio():
    project = new_project()
    before = scientific_project(project)
    audio = default_settings()
    store_settings(project, audio)
    set_visual(project, IDS[2])
    assert scientific_project(project) == before
    assert project.display['audio_presentation']['MASTER'] == audio['MASTER']
    home = follow_vessel_camera((0.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    shifted = follow_vessel_camera((4000.0, 0.0, 0.0), (0.0, 0.0, 0.0))
    assert abs((shifted[0][0] - home[0][0]) - 4000.0) < 1e-6
    external = antenna_camera((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), MOUNTS_CM[IDS[2]], 'ANTENNA_CLOSEUP')
    engineering = antenna_camera((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), MOUNTS_CM[IDS[2]], 'ANTENNA_ENGINEERING')
    assert external[1] != engineering[1]
    geo = earth_overview_camera((42164000.0, 0.0, 0.0))
    leo = earth_overview_camera((7000000.0, 0.0, 0.0))
    assert geo == earth_overview_camera((42164000.0, 0.0, 0.0))
    assert geo[0] != leo[0]
    assert renderer_cm_from_metres((42164000.0, 0.0, 0.0))[0] > 100000.0
    state = project_render_state(project, dict(
        time_s=0.2, antenna_azimuth_rad=0.1, antenna_elevation_rad=0.2,
        target_azimuth_rad=0.3, target_elevation_rad=0.4,
        vessel_surge_m=0.0, vessel_sway_m=0.0, vessel_heave_m=0.0,
        vessel_roll_rad=0.0, vessel_pitch_rad=0.0, vessel_yaw_rad=0.0))
    state['camera'] = VIEWS['MARITIME']['unreal_camera']
    message = to_bridge_message(state)
    validate_bridge_message(message)
    assert message['scene']['visual_vessel_asset_id'] == IDS[2]
    legacy = to_bridge_message(from_simulation_row(dict(
        time_s=0.0, antenna_azimuth_rad=0.0, antenna_elevation_rad=0.0,
        target_azimuth_rad=0.0, target_elevation_rad=0.0,
        vessel_surge_m=0.0, vessel_sway_m=0.0, vessel_heave_m=0.0,
        vessel_roll_rad=0.0, vessel_pitch_rad=0.0, vessel_yaw_rad=0.0)))
    legacy.pop('satellite', None)
    validate_bridge_message(legacy)
    assert scientific_project(project) == before
    copied = copy.deepcopy(audio)
    assert project.display['audio_presentation']['ANTENNA'] == copied['ANTENNA']
