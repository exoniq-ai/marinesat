"""Prescribed heading maneuver, visual playback interpolation and GPU sea equivalence."""
import math

import numpy as np
import pytest

from marine_sat_sim.application.maneuvers import (
    HeadingProfile, LIMITATIONS, PREFIX, TYPES, crosses_az_limit, segments, split, to_overrides, validate_key, wrap)
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.math.rotations import euler_rotation, Rz, Ry
from marine_sat_sim.visualization.playback import (
    PlaybackClock, interpolate_attitude, lerp_angle, live_visual_row, visual_row, wrap_delta)


# ---------------------------------------------------------------- heading profile
def test_profile_is_c2_without_instant_turns():
    p = segments(dict(type=TYPES.index('STARBOARD'), initial_heading_rad=.2, change_rad=math.radians(40),
                      rate_rad_s=math.radians(4), start_s=1.))
    (start, delta, T), = p.segments
    assert delta == pytest.approx(math.radians(40)) and T == pytest.approx(1.875*delta/math.radians(4))
    for order in (1, 2):
        assert abs(float(p(start, order))) < 1e-12 and abs(float(p(start+T, order))) < 1e-12
    t = np.arange(0., start+T+2., .002)
    psi = p(t)
    assert psi[0] == pytest.approx(.2) and psi[-1] == pytest.approx(.2+delta)
    assert np.max(np.abs(np.diff(psi))) <= math.radians(4)*.002*(1+1e-6)
    assert p.peak_rate() == pytest.approx(math.radians(4))
    # numerical derivative matches the analytic rate/acceleration
    assert np.allclose(np.gradient(psi, t), p(t, 1), atol=2e-5)
    assert np.allclose(np.gradient(p(t, 1), t), p(t, 2), atol=2e-4)


def test_port_is_negative_and_course_change_takes_shortest_path():
    port = segments(dict(type=TYPES.index('PORT'), change_rad=.3))
    assert port.segments[0][1] == pytest.approx(-.3)
    course = segments(dict(type=TYPES.index('COURSE CHANGE'), initial_heading_rad=math.radians(350),
                           target_heading_rad=math.radians(10)))
    assert course.segments[0][1] == pytest.approx(math.radians(20))
    forced = segments(dict(type=TYPES.index('COURSE CHANGE'), initial_heading_rad=math.radians(350),
                           target_heading_rad=math.radians(10), direction=-1))
    assert forced.segments[0][1] == pytest.approx(math.radians(-340))


def test_s_curve_returns_to_initial_heading_and_straight_is_constant():
    s = segments(dict(type=TYPES.index('S-CURVE'), initial_heading_rad=1., change_rad=.25, rate_rad_s=.05, hold_s=2.))
    assert s.final() == pytest.approx(1.) and len(s.segments) == 3
    t = np.linspace(0, 60, 3001)
    assert np.max(s(t)) == pytest.approx(1.25) and np.min(s(t)) == pytest.approx(.75)
    straight = segments(dict(type=0, initial_heading_rad=.4))
    assert np.all(straight(t) == .4) and straight.peak_rate() == 0


def test_validation_rejects_unknown_and_out_of_range():
    with pytest.raises(ValueError):
        validate_key(PREFIX+'rudder_angle', 1.)
    with pytest.raises(ValueError):
        validate_key(PREFIX+'rate_rad_s', 1.)
    with pytest.raises(ValueError):
        to_overrides(dict(type='CUSTOM', seg1_delta_rad=.3, seg1_start_s=0., seg2_delta_rad=.3, seg2_start_s=1., rate_rad_s=.01))
    project = new_project()
    project.experiment_overrides = {PREFIX+'type': 99}
    with pytest.raises(ValueError):
        project.validate_project()


def test_absent_maneuver_keeps_build_identical():
    assert split({}) == ({}, {})
    a, b = build_scenario(new_project()), build_scenario(new_project())
    assert np.array_equal(a.initial_state, b.initial_state)
    assert not hasattr(a, 'heading_maneuver') and type(a.motion).__name__ == 'HydroMotion'
    assert 'heading_maneuver' not in a.configuration()


def test_az_limit_warning_uses_existing_travel():
    profile = HeadingProfile(0., [(0., math.radians(-30), 10.)])
    assert crosses_az_limit(profile, math.radians(160), 20.)
    assert not crosses_az_limit(HeadingProfile(0., [(0., math.radians(30), 10.)]), math.radians(160), 20.)


@pytest.fixture(scope='module')
def maneuver_rows():
    base = new_project(); base.duration_s = 2.
    turn = new_project(); turn.duration_s = 2.
    turn.experiment_overrides = to_overrides(dict(type='STARBOARD', initial_heading_rad=math.radians(5),
        change_rad=math.radians(10), rate_rad_s=math.radians(10), start_s=.1))
    scenario = build_scenario(turn)
    rows = SimulationEngine(.002, 2.).run(scenario)
    rows0 = SimulationEngine(.002, 2.).run(build_scenario(base))
    return scenario, rows, rows0


def test_maneuver_yaw_is_seakeeping_plus_prescribed(maneuver_rows):
    scenario, rows, rows0 = maneuver_rows
    profile = scenario.motion.heading_profile
    t = np.array([r['time_s'] for r in rows])
    yaw = np.array([r['vessel_yaw_rad'] for r in rows]); yaw0 = np.array([r['vessel_yaw_rad'] for r in rows0])
    assert np.max(np.abs(yaw - yaw0 - profile(t))) < 1e-12
    for key in ('vessel_roll_rad', 'vessel_pitch_rad', 'vessel_heave_m', 'vessel_surge_m'):
        assert all(a[key] == b[key] for a, b in zip(rows, rows0))
    config = scenario.configuration()['heading_maneuver']
    assert config['classification'] == 'PRESCRIBED_HEADING_MANEUVER' and config['limitations'] == list(LIMITATIONS)


def test_true_los_is_target_defined_and_boresight_chain_is_yaw_az_el(maneuver_rows):
    scenario, rows, rows0 = maneuver_rows
    for row, ref in zip(rows[::50], rows0[::50]):
        r = euler_rotation(row['vessel_roll_rad'], row['vessel_pitch_rad'], row['vessel_yaw_rad'])
        r0 = euler_rotation(ref['vessel_roll_rad'], ref['vessel_pitch_rad'], ref['vessel_yaw_rad'])
        los = r@Rz(row['target_azimuth_rad'])@Ry(row['target_elevation_rad'])@np.array([1., 0, 0])
        los0 = r0@Rz(ref['target_azimuth_rad'])@Ry(ref['target_elevation_rad'])@np.array([1., 0, 0])
        assert np.allclose(los, los0, atol=1e-9)  # TRUE LOS does not rotate with the vessel
        bore = r@Rz(row['antenna_azimuth_rad'])@Ry(row['antenna_elevation_rad'])@np.array([1., 0, 0])
        error = math.degrees(math.acos(max(-1., min(1., float(bore@los)))))
        assert error == pytest.approx(row['pointing_error_deg'], abs=1e-6)
    # initial alignment at the initial heading: body target AZ = NED AZ - psi0
    from marine_sat_sim.satellite.geo import az_el
    los, _ = scenario.satellite.line_of_sight(scenario.latitude, scenario.longitude, scenario.altitude)
    assert rows[0]['antenna_azimuth_rad'] == pytest.approx(wrap(az_el(los)[0] - math.radians(5)), abs=1e-12)


# ---------------------------------------------------------------- playback
def test_angle_interpolation_never_unwinds():
    a, b = math.radians(359), math.radians(1)
    assert math.degrees(wrap_delta(a, b)) == pytest.approx(2)
    assert math.degrees(lerp_angle(a, b, .5)) % 360 == pytest.approx(0, abs=1e-9)
    ra = dict(vessel_roll_rad=0., vessel_pitch_rad=0., vessel_yaw_rad=math.radians(179))
    rb = dict(vessel_roll_rad=0., vessel_pitch_rad=0., vessel_yaw_rad=math.radians(-179))
    _, _, yaw = interpolate_attitude(ra, rb, .5)
    assert math.degrees(yaw) == pytest.approx(180)


def _rows(n=40, dt=.05):
    return [dict(time_s=i*dt, vessel_surge_m=0., vessel_sway_m=0., vessel_heave_m=math.sin(i*dt),
                 vessel_roll_rad=.01*i, vessel_pitch_rad=0., vessel_yaw_rad=0., antenna_azimuth_rad=.02*i,
                 antenna_elevation_rad=.5, target_azimuth_rad=.02*i, target_elevation_rad=.5,
                 pointing_error_deg=float(i)) for i in range(n)]


def test_visual_row_keeps_scientific_sample_fields():
    rows = _rows(); times = [r['time_s'] for r in rows]
    v = live_visual_row(rows, times, .125)
    assert v['sample_time_s'] == pytest.approx(.1) and v['pointing_error_deg'] == 2.
    assert v['vessel_heave_m'] == pytest.approx(rows[2]['vessel_heave_m'] + (rows[3]['vessel_heave_m']-rows[2]['vessel_heave_m'])*.5)
    assert v['visual_interpolated'] and v['time_s'] == pytest.approx(.125)
    assert rows[2]['time_s'] == pytest.approx(.1) and 'visual_time_s' not in rows[2]  # source untouched
    exact = visual_row(rows[4], rows[5], 0., .2)
    assert exact['vessel_roll_rad'] == rows[4]['vessel_roll_rad'] and not exact['visual_interpolated']


def test_playback_clock_buffers_without_extrapolation():
    clock = PlaybackClock(); wall = 0.; newest = 0.; visual = []
    for k in range(600):  # producer: batch of 0.05 s every 0.30 s wall (RTF 1/6)
        wall += 1/60
        if k % 18 == 0:
            newest += .05
        clock.observe(wall, newest)
        t, state = clock.advance_live(wall, producing=True)
        assert t <= newest + 1e-12
        visual.append(t)
    steps = np.diff(visual[120:])
    assert np.all(steps >= 0) and np.std(steps)/np.mean(steps) < .05
    assert clock.real_time_factor(wall) == pytest.approx(1/6, rel=.1)
    # producer stalls -> visual holds at newest and reports BUFFERING
    for _ in range(120):
        wall += 1/60; t, state = clock.advance_live(wall, producing=True)
        assert t <= newest + 1e-12
    assert state == 'BUFFERING' and clock.underruns >= 1
    t, state = clock.advance_live(wall + .1, producing=True, paused=True)
    assert state == 'PAUSED'


# ---------------------------------------------------------------- GPU sea
def test_gpu_sea_matches_cpu_visual_sea():
    from marine_sat_sim.application.service import replay_wave_components
    from marine_sat_sim.application.visual_geometry import OceanSurface, visual_sea_detail
    from marine_sat_sim.visualization.gpu_ocean import reference_surface, wave_table
    waves = dict(hs_m=2.5, tp_s=9., gamma=3.3, bins=128, seed=7, direction_rad=.4, omega_min=.2, omega_max=3.)
    components = replay_wave_components({'configuration': {'waves': waves}})
    surface = OceanSurface('LOW'); pick = np.arange(0, len(surface.vertices), 7)
    v, n = surface.sample(components, 12.3)
    cpu_v, cpu_n = visual_sea_detail(v[pick], n[pick], 12.3, components=components)
    table, recorded, detail, heading, hs = wave_table(components)
    y, normal = reference_surface(surface.vertices[pick, 0], surface.vertices[pick, 2], 12.3, table, recorded, detail, heading)
    assert hs == pytest.approx(2.5, rel=.05)
    assert np.max(np.abs(y - cpu_v[:, 1])) < 1e-4
    assert np.max(np.abs(normal - cpu_n)) < 1e-4


# ---------------------------------------------------------------- lock notification hysteresis
def test_lock_cue_hysteresis_does_not_chatter_and_keeps_criterion():
    from marine_sat_sim.application.engineering_audio import LockAudioTracker, LOCK_MIN_SPACING_S
    tracker = LockAudioTracker(); tol = 1.

    def reading(error):
        locked = error <= tol  # recorded criterion unchanged
        return dict(state='GEOMETRIC POINTING LOCK' if locked else 'ACQUIRING / OUT OF TOLERANCE',
                    error=error, tolerance=tol, locked=locked)
    events = []; t = 0.
    tracker.update(reading(2.), t)
    for k in range(4000):  # error hovering around the criterion: 0.95 .. 1.05
        t += .01; events += [e for e in tracker.update(reading(1. + .05*math.sin(k*.7)), t)]
    assert events == []
    for _ in range(200):
        t += .01; events += tracker.update(reading(.5), t)
    assert [e[0] for e in events] == ['GEOMETRIC_LOCK_ENTER']
    for _ in range(800):
        t += .01; events += tracker.update(reading(1.4), t)
    names = [e[0] for e in events]
    assert names == ['GEOMETRIC_LOCK_ENTER', 'GEOMETRIC_LOCK_LOST']
    assert events[1][1]['time_s'] - events[0][1]['time_s'] >= LOCK_MIN_SPACING_S - 1e-9


def test_fast_component_rotation_matches_full_rebuild():
    from marine_sat_sim.visualization.bench_components import component_nodes, rotate_assembly_nodes
    from marine_sat_sim.visualization.service_sequence import offset_nodes
    project = new_project(); mount = [.3, 4.1, -1.2]
    base = offset_nodes(component_nodes(project, mount, 0., 0.), 'NORMAL', 0.)
    for az in (.4, -2.9, 3.1):
        full = offset_nodes(component_nodes(project, mount, az, 0.), 'NORMAL', az)
        fast = rotate_assembly_nodes(base, mount, az)
        assert len(full) == len(fast)
        for a, b in zip(full, fast):
            assert set(a) == set(b)
            for key in a:
                if isinstance(a[key], (list, tuple)) and a[key] and isinstance(a[key][0], (int, float)):
                    assert np.allclose(a[key], b[key], atol=1e-12), key
                else:
                    assert a[key] == b[key], key


def test_normal_mode_leads_do_not_depend_on_azimuth():
    from marine_sat_sim.visualization.bench_components import component_nodes
    from marine_sat_sim.visualization.service_sequence import offset_nodes
    from marine_sat_sim.visualization.attachments import cable_states
    project = new_project(); mount = [.3, 4.1, -1.2]
    a = cable_states(offset_nodes(component_nodes(project, mount, 0., 0.), 'NORMAL', 0.))
    b = cable_states(offset_nodes(component_nodes(project, mount, 1.3, 0.), 'NORMAL', 1.3))
    for role in a:
        assert a[role]['state'] == b[role]['state'] and np.allclose(a[role]['path'], b[role]['path'])
