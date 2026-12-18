"""Master audit — GUI specialist B, pure-python part (no Qt).

A6-01 playback clock recovery after an observe gap, D-01/D-02/D-14 tracking readout source and
wording, D-03 Unreal LOS frame, A3-01 displayed yaw wrap, A3-02 heading display from run metadata.
"""
import math

import numpy as np
import pytest

from marine_sat_sim.visualization.playback import PlaybackClock
from marine_sat_sim.visualization.service_sequence import tracking_readout, RECORDED_CRITERION
from marine_sat_sim.visualization.watch import hud_readout, visual_sea_state
from marine_sat_sim.application.render_scene_state import from_simulation_row, to_bridge_message, validate_bridge_message


# ---------------------------------------------------------------- A6-01
def _run_clock(gap_s=20.):
    """Producer: RTF 0.17 (0.05 s batch every 0.30 s wall). Visual clock observed only until the
    'tab switch', then neither observed nor advanced for gap_s, then resumed (loop pattern)."""
    clock = PlaybackClock(); wall = 0.; newest = 0.
    for k in range(600):
        wall += 1/60
        if k % 18 == 0:
            newest += .05
        clock.observe(wall, newest); clock.advance_live(wall, producing=True)
    away_frames = int(gap_s*60)
    for k in range(away_frames):          # away: producer keeps going, loop does nothing
        wall += 1/60
        if k % 18 == 0:
            newest += .05
    return clock, wall, newest


def test_clock_keeps_lag_small_when_observe_continues_through_the_gap():
    """The fix keeps observe()+advance_live() running while the 3D tab is not current."""
    clock = PlaybackClock(); wall = 0.; newest = 0.
    for k in range(600 + 20*60):
        wall += 1/60
        if k % 18 == 0:
            newest += .05
        clock.observe(wall, newest); clock.advance_live(wall, producing=True)
    assert clock.lag_batches() < 3.


def test_clock_resync_recovers_within_one_second_after_a_20_s_gap():
    clock, wall, newest = _run_clock(20.)
    # Returning: the old loop would present tail[0] stepping at batch cadence for ~1 min.
    wall += 1/60; clock.observe(wall, newest)
    t, _ = clock.advance_live(wall, producing=True)
    assert newest - t > 3.                              # the legacy lag (≈3.4 s) is reproduced
    t, state = clock.resync(wall, newest, producing=True)
    assert state in ('PLAYING', 'BUFFERING') and t <= newest + 1e-12
    for k in range(60):                                # 1 s back on the tab
        wall += 1/60
        if k % 18 == 0:
            newest += .05
        clock.observe(wall, newest); t, _ = clock.advance_live(wall, producing=True)
        assert t <= newest + 1e-12                      # still no extrapolation
    assert clock.lag_batches() < 3.
    assert clock.real_time_factor(wall) == pytest.approx(1/6, rel=.15)   # producer measurement kept


# ---------------------------------------------------------------- D-01 / D-14
def _row(**kw):
    row = dict(pointing_error_deg=.1, satellite_visible=True, antenna_azimuth_rad=.2, antenna_elevation_rad=.6,
               target_azimuth_rad=.2, target_elevation_rad=.6)
    row.update(kw); return row


def test_recorded_criterion_wins_and_is_labelled_as_recorded_not_user():
    policy = dict(pointing_tolerance_rad=math.radians(.2), criterion_source='USER-DEFINED POINTING ERROR REQUIREMENT')
    t = tracking_readout(_row(pointing_error_deg=.5, tracking_tolerance_rad=math.radians(1.)), policy)
    assert t['locked'] and t['tolerance'] == pytest.approx(1.)
    assert t['tolerance_source'] == RECORDED_CRITERION and 'USER' not in t['tolerance_source']
    p = tracking_readout(_row(pointing_error_deg=.5), policy)              # no recorded criterion: policy applies
    assert not p['locked'] and p['tolerance_source'] == 'USER-DEFINED POINTING ERROR REQUIREMENT'
    assert p['state'] == 'OUT OF TOLERANCE' and 'ACQUIRING' not in p['state']   # D-14


def test_tracking_text_states_user_requirement_separately():
    pytest.importorskip('PySide6')
    from marine_sat_sim.gui import viewport as vp
    policy = dict(pointing_tolerance_rad=math.radians(.2), criterion_source='USER-DEFINED POINTING ERROR REQUIREMENT')
    sci = _row(pointing_error_deg=.5, tracking_tolerance_rad=math.radians(1.))
    text = vp.Viewport.tracking_text(tracking_readout(sci, policy), sci, policy, 1.0, 'TARGET')
    assert 'criterion 1° (RECORDED SCENARIO CRITERION)' in text
    assert 'user requirement 0.2° NOT the lock criterion of this run (recorded 1°)' in text
    assert 'USER REQUIREMENT NOT MET' in text
    assert 'AZ (body)' in text and 'EL (body)' in text                       # D-13


# ---------------------------------------------------------------- A3-01
def test_hud_yaw_is_wrapped_to_0_360_for_display_only():
    row = dict(time_s=1., vessel_roll_rad=0., vessel_pitch_rad=0., vessel_yaw_rad=math.radians(370.),
               antenna_azimuth_rad=0., antenna_elevation_rad=0., pointing_error_deg=0.)
    sea = visual_sea_state(1., 8., 0., 1.)
    out = hud_readout(row, 'FOLLOW', sea, 'ENGINEERING', 'RUNNING')
    assert out['yaw_deg'] == pytest.approx(10.)
    assert 'Y 10.0°' in out['text']
    assert row['vessel_yaw_rad'] == pytest.approx(math.radians(370.))        # the data row is untouched
    minus = hud_readout(dict(row, vessel_yaw_rad=math.radians(-90.)), 'FOLLOW', sea, 'ENGINEERING', 'RUNNING')
    assert minus['yaw_deg'] == pytest.approx(270.)


# ---------------------------------------------------------------- D-03
def _sim_row(yaw, target_az=0., target_el=0.):
    return dict(time_s=0., vessel_surge_m=0., vessel_sway_m=0., vessel_heave_m=0., vessel_roll_rad=0., vessel_pitch_rad=0.,
                vessel_yaw_rad=yaw, antenna_azimuth_rad=target_az, antenna_elevation_rad=target_el,
                target_azimuth_rad=target_az, target_elevation_rad=target_el, pointing_error_rad=0.)


def test_unreal_los_is_rotated_into_ned_by_the_vessel_attitude():
    state = from_simulation_row(_sim_row(math.radians(90.)))
    assert np.allclose(state['required_los_ned'], (0., 1., 0.), atol=1e-12)
    assert np.allclose(state['actual_boresight_ned'], (0., 1., 0.), atol=1e-12)
    assert np.allclose(state['required_los_body'], (1., 0., 0.), atol=1e-12)
    assert state['origin'].startswith('ANTENNA_MOUNT_ROOT (not aperture)')
    message = validate_bridge_message(to_bridge_message(state))
    assert message['tracking']['origin'].startswith('ANTENNA_MOUNT_ROOT')
    zero = from_simulation_row(_sim_row(0.))
    assert np.allclose(zero['required_los_ned'], (1., 0., 0.), atol=1e-12)   # yaw 0: unchanged from before


# ---------------------------------------------------------------- A3-02
def test_heading_display_is_built_from_the_run_configuration():
    pytest.importorskip('PySide6')
    from marine_sat_sim.gui.viewport import Viewport
    from marine_sat_sim.application.maneuvers import segments, TYPES
    values = dict(type=TYPES.index('COURSE CHANGE'), initial_heading_rad=math.radians(70.),
                  target_heading_rad=math.radians(110.), direction=0, rate_rad_s=math.radians(5.), start_s=3.)
    profile = segments(values)
    config = dict(waves=dict(hs_m=2.5, tp_s=9.), heading_maneuver=dict(profile.summary(), type='COURSE CHANGE',
                  classification='PRESCRIBED_HEADING_MANEUVER'))
    display = Viewport.maneuver_display_from_config(config)
    assert display['type'] == 'COURSE CHANGE' and display['source'] == 'RUN METADATA'
    assert display['target_deg'] == pytest.approx(110.) and display['sea'] == 'ROUGH'
    a, b = display['segments'][0]
    assert a == pytest.approx(3.) and b > a
    straight = Viewport.maneuver_display_from_config(dict(waves=dict(hs_m=1., tp_s=7.)))
    assert straight['type'] == 'STRAIGHT' and straight.get('target_deg') is None and not straight.get('segments')
