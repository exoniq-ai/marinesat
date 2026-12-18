"""Regression: Viewport.present() with the wake visible and no real vessel model (UnboundLocalError on ``P``).

``present()`` imported ``P`` inside ``if decision['use_real_vessel']:``, which made ``P`` a local name of the whole
function; with ``use_real_vessel`` False (vessel mesh missing, legacy or unknown visual) and the wake drawn (speed above
about 0.31 m/s) the wake code raised UnboundLocalError. See INDEPENDENT_REVIEW/09_VIEWPORT_FIX.md.
"""
import pytest

pytest.importorskip('PySide6')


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


def _present(qt, speed_m_s, mesh_ok, visual_id=None):
    from marine_sat_sim.gui.viewport import Viewport
    vp = Viewport()
    vp.bridge.value.update(hud_mode='ENGINEERING', mode='RUNNING', visual_illustrated_speed_m_s=speed_m_s)
    vp.vessel_mesh_ok = mesh_ok
    if visual_id is not None:
        vp.visual_vessel_id = visual_id
    vp.present(_row())
    return vp.bridge.value


def test_wake_is_drawn_without_the_vessel_mesh(qt):
    from marine_sat_sim.visualization.research_vessel_mesh import VISUAL_ID
    frame = _present(qt, 3., mesh_ok=False, visual_id=VISUAL_ID)
    assert frame['use_real_vessel'] is False and frame['watch_status'] == 'FAIL'
    assert frame['wake_visible'] and frame['wake_gate'] == 1.


def test_wake_is_drawn_for_the_legacy_procedural_visual(qt):
    from marine_sat_sim.visualization.visual_asset import LEGACY_ID
    frame = _present(qt, 3., mesh_ok=True, visual_id=LEGACY_ID)
    assert frame['use_real_vessel'] is False and frame['legacy_procedural'] and frame['wake_visible']


def test_no_wake_below_the_speed_gate_without_the_vessel_mesh(qt):
    from marine_sat_sim.visualization.research_vessel_mesh import VISUAL_ID
    frame = _present(qt, .3, mesh_ok=False, visual_id=VISUAL_ID)
    assert frame['use_real_vessel'] is False and not frame['wake_visible']


def test_wake_with_the_real_vessel_is_unchanged(qt):
    from marine_sat_sim.visualization.research_vessel_mesh import VISUAL_ID
    frame = _present(qt, 3., mesh_ok=True, visual_id=VISUAL_ID)
    assert frame['use_real_vessel'] is True and frame['wake_visible'] and 'mount_world' in frame
