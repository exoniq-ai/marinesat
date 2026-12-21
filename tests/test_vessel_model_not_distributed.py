"""Fallback when the third-party "Research Vessel II" model is not distributed (see THIRD_PARTY_NOTICES.md).

Without ``research-vessel-ii.zip`` and ``data/assets/visuals/research-vessel-ii/`` the interface must draw the generic
procedural hull, show no error box, keep the watch view working and leave the numerical results unchanged.
"""
import pytest

pytest.importorskip('PySide6')

from marine_sat_sim.locations import resource_root
from marine_sat_sim.visualization.research_vessel_mesh import (
    LEGACY_ID, SOURCE_ZIP, repository_root, runtime_cache, texture_dir)

ROOT = repository_root()
no_model = pytest.mark.skipif(
    (ROOT / SOURCE_ZIP).exists() or runtime_cache(ROOT).exists(),
    reason='Research Vessel II asset is present; the fallback is not taken')


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path / 'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _row(t=1.0):
    return dict(time_s=t, vessel_surge_m=0., vessel_sway_m=0., vessel_heave_m=0., vessel_roll_rad=0., vessel_pitch_rad=0.,
                vessel_yaw_rad=0., antenna_azimuth_rad=.3, antenna_elevation_rad=.7, target_azimuth_rad=.3,
                target_elevation_rad=.7, az_motor_current_A=1., el_motor_current_A=1., pointing_error_deg=.1,
                satellite_visible=True, az_limit_hit=False, el_limit_hit=False, az_current_limit_active=False,
                el_current_limit_active=False)


@no_model
def test_no_model_file_is_distributed():
    assert not (ROOT / SOURCE_ZIP).exists()
    assert not texture_dir(ROOT).exists() and not runtime_cache(ROOT).exists()
    assert not list((resource_root() / 'assets').rglob('research-vessel-ii*'))


@no_model
def test_viewport_falls_back_to_the_generic_hull(qt):
    from marine_sat_sim.gui.viewport import Viewport
    vp = Viewport()
    assert vp.vessel_mesh_ok is False and vp.visual_vessel_id == LEGACY_ID
    assert vp.bridge.value['legacy_procedural'] is True and vp.bridge.value['watch_status'] == 'LEGACY'
    assert 'MESH MISSING' not in vp.bridge.value['identity_banner']
    assert vp.status() != vp.Status.Error, [e.toString() for e in vp.errors()]


@no_model
@pytest.mark.parametrize('speed_m_s', [0., 3.])
def test_watch_view_runs_with_the_generic_hull(qt, speed_m_s):
    from marine_sat_sim.gui.viewport import Viewport
    vp = Viewport()
    vp.bridge.value.update(hud_mode='ENGINEERING', mode='RUNNING', visual_illustrated_speed_m_s=speed_m_s)
    vp.present(_row())
    frame = vp.bridge.value
    assert frame['legacy_procedural'] and not frame['use_real_vessel'] and frame['watch_status'] == 'LEGACY'
    assert bool(frame['wake_visible']) == (speed_m_s > 1.)
    assert 'VISUALIZATION FAILED' not in frame['hud_text'] and 'MESH MISSING' not in frame['identity_banner']


@no_model
def test_startup_rest_view_has_no_failure_state(qt):
    from marine_sat_sim.gui.viewport import Viewport
    vp = Viewport()
    vp.publish_startup_rest()
    frame = vp.bridge.value
    assert frame['legacy_procedural'] and frame['watch_status'] == 'LEGACY'
    assert 'VISUALIZATION FAILED' not in frame['hud_text']


def _check_renderer(visual_vessel_id):
    from types import SimpleNamespace
    from marine_sat_sim.gui.main import MainWindow
    shown = []
    viewport = SimpleNamespace(status=lambda: 'ready', Status=SimpleNamespace(Error='error'), vessel_mesh_ok=False,
                               visual_vessel_id=visual_vessel_id)
    window = SimpleNamespace(viewport=viewport, report_error=lambda *args, **kwargs: shown.append(args))
    MainWindow.check_renderer(window)
    return shown


def test_main_window_shows_no_error_box_for_the_generic_hull(qt):
    pytest.importorskip('pyqtgraph')
    assert _check_renderer(LEGACY_ID) == []


def test_main_window_keeps_the_error_box_for_other_mesh_failures(qt):
    pytest.importorskip('pyqtgraph')
    from marine_sat_sim.visualization.research_vessel_mesh import VISUAL_ID
    shown = _check_renderer(VISUAL_ID)
    assert len(shown) == 1 and 'Vessel visual resource is unavailable' in shown[0][0]


def test_load_failure_with_the_archive_present_keeps_the_fail_state(qt, monkeypatch, tmp_path):
    """The generic hull is taken only when the archive is absent; a broken model must stay visible as a failure."""
    import zipfile
    from marine_sat_sim.gui import errors
    from marine_sat_sim.visualization import research_vessel_mesh as mesh
    (tmp_path / SOURCE_ZIP).write_bytes(b'not a zip')
    monkeypatch.setattr(mesh, 'repository_root', lambda: tmp_path)

    def broken(*args, **kwargs):
        raise zipfile.BadZipFile('broken archive')
    monkeypatch.setattr(mesh, 'load_material_groups', broken)
    records = []

    class Recorder:
        def info(self, *args): records.append(('info', args))
        def warning(self, *args): records.append(('warning', args))
    monkeypatch.setattr(errors, 'application_log', lambda: Recorder())
    from marine_sat_sim.gui.viewport import Viewport
    vp = Viewport()
    frame = vp.bridge.value
    assert vp.vessel_mesh_ok is False and vp.visual_vessel_id != LEGACY_ID
    assert frame['watch_status'] == 'FAIL' and 'MESH MISSING' in frame['identity_banner']
    assert not frame.get('legacy_procedural')
    assert [level for level, _ in records] == ['warning'] and 'BadZipFile' in records[0][1]


@no_model
@pytest.mark.parametrize('hud_mode', ['FULL', 'PAPER'])
def test_hud_names_the_generic_hull_not_the_missing_model(qt, hud_mode):
    from marine_sat_sim.gui.viewport import Viewport
    vp = Viewport()
    vp.bridge.value.update(hud_mode=hud_mode, mode='RUNNING', visual_illustrated_speed_m_s=0.)
    vp.present(_row())
    text = vp.bridge.value['hud_text']
    assert 'Research Vessel II' not in text and 'Generic procedural hull' in text
    vp.lifecycle_state('PAUSED')
    assert 'Research Vessel II' not in vp.bridge.value['hud_text']
    vp.publish_startup_rest()
    assert 'Research Vessel II' not in vp.bridge.value['hud_text']


def test_hud_names_the_research_vessel_by_default():
    from marine_sat_sim.visualization.watch import hud_readout, visual_sea_state
    sea = visual_sea_state(1., 7., 0., 0.)
    for mode in ('FULL', 'PAPER'):
        assert 'Research Vessel II' in hud_readout(_row(), 'FOLLOW', sea, mode, 'READY')['text']
    assert 'Generic procedural hull' in hud_readout(_row(), 'FOLLOW', sea, 'PAPER', 'READY', vessel='Generic procedural hull')['text']
