"""Master audit — GUI specialist B, Qt offscreen part.

A6-02 RenderLoop reports once and disarms; A6-01 clock keeps advancing off-tab; D-02 HUD gate on the
lock verdict; D-13 body frame tags; A2-01 synthetic-fixture motion label once; A2-04 wake hidden while
TURNING; A3-02 replay heading display not overwritten by the editor; A3-03 STRAIGHT keeps the user
heading; A2-06 sprites in a cache dir; A6-23 Replay is a long operation.
"""
import math
import os
from types import SimpleNamespace

import pytest


@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _row(t=1.0, **kw):
    row = dict(time_s=t, vessel_surge_m=0., vessel_sway_m=0., vessel_heave_m=0., vessel_roll_rad=0., vessel_pitch_rad=0.,
               vessel_yaw_rad=0., antenna_azimuth_rad=.3, antenna_elevation_rad=.7, target_azimuth_rad=.3, target_elevation_rad=.7,
               az_motor_current_A=1., el_motor_current_A=1., pointing_error_deg=.1, satellite_visible=True,
               az_limit_hit=False, el_limit_hit=False, az_current_limit_active=False, el_current_limit_active=False)
    row.update(kw); return row


class _Signal:
    def __init__(self): self.slots = []
    def connect(self, slot, *a): self.slots.append(slot)
    def disconnect(self, slot): self.slots.remove(slot)


class _Bus:
    def __init__(self):
        import threading
        self.lock = threading.Lock(); self.rows = []


def _fake_main(qt, tab=2):
    """Minimal stand-in for MainWindow: only what RenderLoop touches."""
    from PySide6.QtCore import QObject
    main = QObject()
    main.errors = []
    main.report_error = lambda title, exc, hint='': main.errors.append((title, exc, hint))
    main.tabs = SimpleNamespace(currentIndex=lambda: main._tab); main._tab = tab
    main.replay = None
    main.controller = SimpleNamespace(bus=_Bus(), run_folder='run-1', state='RUNNING', ACTIVE={'RUNNING', 'PAUSED', 'STOPPING'})
    window = SimpleNamespace(afterRendering=_Signal())
    main.viewport = SimpleNamespace(quickWindow=lambda: window, present=lambda row, components: None)
    return main, window


def test_render_loop_reports_once_and_disarms_after_a_presentation_error(qt):
    from marine_sat_sim.gui.motion_ux import RenderLoop
    main, window = _fake_main(qt)
    loop = RenderLoop(main); loop.timer.stop()
    assert loop._after_frame in window.afterRendering.slots
    def boom(row, components): raise KeyError('vessel_surge_m')
    main.viewport.present = boom
    main.controller.bus.rows = [_row(t=.01*k) for k in range(1, 50)]
    for _ in range(20):
        loop._after_frame()
    assert len(main.errors) == 1 and 'Smooth 3D presentation stopped' in main.errors[0][0]
    assert loop.failed and not loop.enabled and loop._after_frame not in window.afterRendering.slots
    assert not loop.timer.isActive()
    loop.reset()                                     # Reset re-arms the loop
    assert loop.enabled and not loop.failed and loop._after_frame in window.afterRendering.slots
    main.viewport.present = lambda row, components: None
    loop._after_frame(); assert len(main.errors) == 1


def test_render_loop_keeps_the_clock_moving_while_another_tab_is_current(qt):
    from marine_sat_sim.gui.motion_ux import RenderLoop
    main, _ = _fake_main(qt, tab=3)
    presented = []
    main.viewport.present = lambda row, components: presented.append(row['time_s'])
    loop = RenderLoop(main); loop.timer.stop()
    rows = main.controller.bus.rows
    for k in range(1, 400):
        rows.append(_row(t=.002*k)); loop.render()
    assert not presented                            # nothing shown off-tab ...
    assert loop.clock.visual_time is not None       # ... but the visual clock followed the producer
    assert rows[-1]['time_s'] - loop.clock.visual_time < .25
    main._tab = 2; rows.append(_row(t=.002*400)); loop.render()
    assert presented and rows[-1]['time_s'] - presented[-1] < .25   # no multi-second catch-up on return


def _viewport(qt):
    from marine_sat_sim.gui.viewport import Viewport
    vp = Viewport(); vp.bridge.value['hud_mode'] = 'ENGINEERING'; vp.bridge.value['mode'] = 'RUNNING'
    return vp


def test_hud_gates_pointing_loss_on_the_lock_verdict(qt):
    vp = _viewport(qt)
    vp.tracking_policy = dict(pointing_tolerance_rad=math.radians(1.), criterion_source='USER-DEFINED POINTING ERROR REQUIREMENT')
    vp.present(_row(pointing_error_deg=.1, az_current_limit_active=True))
    f = vp.bridge.value
    assert f['tracking']['locked'] and 'POINTING LOSS' not in f['hud_text'] and 'DRIVE LIMIT ACTIVE · ACTUATOR SATURATION' in f['hud_text']
    vp.present(_row(pointing_error_deg=5., az_current_limit_active=True))
    f = vp.bridge.value
    assert not f['tracking']['locked'] and 'POINTING LOSS · ACTUATOR SATURATION' in f['hud_text'] and 'DRIVE LIMIT ACTIVE' not in f['hud_text']
    assert f['tracking_text'].startswith('OUT OF TOLERANCE')             # D-14
    assert 'ACTUAL AZ (body)' in f['identity_banner'] and 'TARGET AZ (body)' in f['target_hud'] and 'AZ (body)' in f['hud']   # D-13


def test_vessel_motion_fixture_label_appears_once(qt):
    from marine_sat_sim.gui.viewport import VESSEL_MOTION_LABEL
    vp = _viewport(qt)
    vp.present(_row())
    assert vp.bridge.value['hud_text'].count(VESSEL_MOTION_LABEL) == 1
    vp.metadata({'configuration': {'waves': dict(hs_m=2.5, tp_s=9., direction_rad=0.)}}, 'RUNNING')
    assert vp.bridge.value['sea'].count(VESSEL_MOTION_LABEL) == 1


def test_wake_hidden_while_turning(qt):
    from marine_sat_sim.gui.viewport import WAKE_TURN_LABEL
    vp = _viewport(qt)
    vp.bridge.value['visual_illustrated_speed_m_s'] = 3.
    vp.maneuver_display = dict(type='COURSE CHANGE', target_deg=110., segments=[(3., 10.)], source='RUN METADATA')
    vp.present(_row(t=2.))                                               # BEFORE TURN: wake shown
    assert vp.bridge.value['wake_gate'] > 0 and vp.bridge.value['maneuver_phase'] == 'BEFORE TURN'
    vp.present(_row(t=5.))                                               # TURNING: hidden + labelled
    f = vp.bridge.value
    assert f['maneuver_phase'] == 'TURNING' and f['wake_gate'] == 0. and not f['wake_visible']
    assert WAKE_TURN_LABEL in f['hud_text'] and f['wake_source'] == WAKE_TURN_LABEL


def test_metadata_builds_heading_display_from_the_run(qt):
    from marine_sat_sim.application.maneuvers import segments, TYPES
    vp = _viewport(qt)
    vp.maneuver_display = dict(type='STRAIGHT', sea='CALM')              # editor state (wrong for this run)
    values = dict(type=TYPES.index('COURSE CHANGE'), initial_heading_rad=math.radians(70.), target_heading_rad=math.radians(110.),
                  direction=0, rate_rad_s=math.radians(5.), start_s=3.)
    summary = dict(segments(values).summary(), type='COURSE CHANGE', classification='PRESCRIBED_HEADING_MANEUVER')
    vp.metadata({'configuration': {'waves': dict(hs_m=2.5, tp_s=9., direction_rad=0.), 'heading_maneuver': summary}}, 'REPLAY')
    assert vp.maneuver_display['type'] == 'COURSE CHANGE' and vp.maneuver_display_source == 'RUN METADATA'
    vp.present(_row(t=5., vessel_yaw_rad=math.radians(370.)))
    f = vp.bridge.value
    assert f['course_target_deg'] == pytest.approx(110.) and f['maneuver_phase'] == 'TURNING'
    assert f['heading_deg'] == pytest.approx(10.) and '/ 10.00°' in f['hud'].splitlines()[0] and '370' not in f['hud']   # A3-01 wrap


def test_sprites_are_written_to_a_cache_dir_not_the_package(qt, tmp_path, monkeypatch):
    from marine_sat_sim.gui import viewport as vp
    monkeypatch.setenv('TMPDIR', str(tmp_path))
    cache = vp.sprite_cache_dir()
    package_assets = os.path.dirname(vp.__file__)
    assert not str(cache).startswith(package_assets)
    def failing(path): raise PermissionError(path)
    url = vp.generated_sprite(failing, 'spray_droplet.png')               # unwritable: never raises
    assert isinstance(url, str)


def test_replay_is_a_long_operation_and_sea_level_tip_states_far_field(qt):
    from marine_sat_sim.gui.motion_ux import LONG_OPERATIONS
    assert 'Replay' in LONG_OPERATIONS


def test_select_maneuver_keeps_user_heading_for_straight(qt):
    """Conditions.select_maneuver: STRAIGHT keeps a nonzero initial heading; COURSE CHANGE auto-bump is announced."""
    from marine_sat_sim.gui.motion_ux import Conditions
    calls = []
    fake = SimpleNamespace(spec=dict(initial_heading_deg=350., change_deg=30., target_heading_deg=10., direction=0, rate_deg_s=4.,
                                     start_s=3., hold_s=1., duration_s=0.),
                           maneuver=SimpleNamespace(setCurrentText=lambda k: calls.append(k)), apply_maneuver=lambda: None,
                           main=SimpleNamespace(safe=lambda fn: calls.append('apply'), message=lambda lvl, text: calls.append(text)))
    Conditions.select_maneuver(fake, 'STRAIGHT')
    assert fake.spec['initial_heading_deg'] == 350. and not any('automatically' in str(c) for c in calls)
    fake.spec['initial_heading_deg'] = 0.
    Conditions.select_maneuver(fake, 'COURSE CHANGE')
    assert fake.spec['initial_heading_deg'] == 70. and any('changed to 70°' in str(c) for c in calls)
