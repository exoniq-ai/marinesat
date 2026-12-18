import math
import pytest
from marine_sat_sim.visualization.presentation_frame import bounds_camera
from marine_sat_sim.visualization.scene_audit import write_scene_audit
from types import SimpleNamespace
import json


@pytest.mark.parametrize('view', ['VESSEL_OVERVIEW', 'VESSEL_ORBIT', 'BOW', 'STERN'])
def test_bounds_camera_fits_sphere_and_preserves_center(view):
    center, extent = (1200., -300., 500.), (1800., 400., 600.)
    camera, target = bounds_camera(center, extent, 37, view)
    assert target == center
    distance = math.dist(camera, target)
    radius = math.sqrt(sum(v*v for v in extent))
    vertical = math.atan(math.tan(math.pi/4)/(16/9))
    assert distance*math.sin(vertical) == pytest.approx(radius*1.15)


def test_bounds_camera_scales_with_asset_not_fixed_distance():
    a, _ = bounds_camera((0,0,0), (100,20,30))
    b, _ = bounds_camera((0,0,0), (1000,200,300))
    assert b == pytest.approx(tuple(v*10 for v in a))


@pytest.mark.parametrize('extent', [(0,0,0), (-1,2,3), (math.nan,2,3)])
def test_invalid_bounds_are_not_silently_framed(extent):
    with pytest.raises(ValueError):
        bounds_camera((0,0,0), extent)


def test_scene_audit_is_exclusive_and_records_errors(tmp_path):
    class BrokenActor:
        def get_actor_label(self):
            raise RuntimeError('actor unavailable')
    class FakeUnreal:
        EditorActorSubsystem = 'actors'
        UnrealEditorSubsystem = 'editor'
        def get_editor_subsystem(self, kind):
            if kind == 'actors':
                return SimpleNamespace(get_all_level_actors=lambda: [BrokenActor()])
            return SimpleNamespace(get_level_viewport_camera_info=lambda: ('location', 'rotation'))
    first = write_scene_audit(FakeUnreal(), 'BEFORE', {'active_visual':'V3'}, tmp_path)
    second = write_scene_audit(FakeUnreal(), 'AFTER', {}, tmp_path)
    assert first != second
    from pathlib import Path
    report = json.loads(Path(first).read_text(encoding='utf-8'))
    assert report['context']['active_visual'] == 'V3'
    assert report['actors'][0]['error'] == 'actor unavailable'
    assert report['classification'] == 'VISUAL_ONLY'
