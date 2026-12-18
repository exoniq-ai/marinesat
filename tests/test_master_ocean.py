"""Master audit — ocean / sea visuals (A2-02, A2-03, A2-05, A2-07, A4-01). Presentation only."""
import re
from pathlib import Path

import numpy as np
import pytest

from marine_sat_sim.application.sea_presets import PRESETS
from marine_sat_sim.application.service import replay_wave_components
from marine_sat_sim.application import visual_geometry as vg
from marine_sat_sim.visualization import gpu_ocean as go

SHADERS = Path(vg.__file__).resolve().parents[1] / 'gui' / 'assets' / 'shaders'


def _components(name, seed=42):
    p = PRESETS[name]
    return replay_wave_components({'configuration': {'waves': dict(hs_m=p.hs_m, tp_s=p.tp_s, gamma=3.3, bins=128, seed=seed,
                                                                     direction_rad=0., omega_min=.2, omega_max=4.)}})


def _visual_hs(params, r, n_t=240, span_s=600.):
    """Time-series visual Hs (4 sigma of the surface elevation) averaged over 8 azimuths at radius r."""
    ang = np.linspace(0, 2*np.pi, 8, endpoint=False) if r > 0 else np.array([0.])
    x, z = r*np.cos(ang), r*np.sin(ang)
    ys = np.array([go.reference_surface_v2(x, z, t, params)[0][:, 1] for t in np.linspace(0., span_s, n_t)])
    return float(np.mean(4*np.std(ys, axis=0)))


# ---------------------------------------------------------------- A2-02 far field
def test_far_field_visual_hs_stays_near_recorded_hs():
    for name in ('MODERATE', 'ROUGH', 'HIGHEST'):
        params = go.wave_table_v2(_components(name), calibrate=False)
        hs = params['hs']
        near = _visual_hs(params, 0.)
        assert abs(near - hs) <= .10*hs, (name, near)        # near-hull sea ~ Hs (unchanged by the lift)
        for r in (600., 2000.):
            assert _visual_hs(params, r) >= .8*hs, (name, r)


def test_recorded_lift_is_035_near_vessel_and_1_far_away():
    lift, dlift = vg.recorded_lift(np.array([0., 10., 50., 1e5]), 1000.)
    assert lift[0] == lift[1] == lift[2] == pytest.approx(.35) and lift[3] == pytest.approx(1.)
    assert np.all(dlift[[0, 1, 2, 3]] == 0.)
    mid, dm = vg.recorded_lift(np.array([.425*1000.]), 1000.)       # ramp midpoint
    assert mid[0] == pytest.approx(.35 + .65*.5) and dm[0] > 0


def test_shader_and_numpy_mirror_use_the_same_lift_expression():
    vert = (SHADERS / 'ocean_gpu.vert').read_text(encoding='utf-8')
    assert 'texelFetch(waveData, ivec2(0, 2), 0).z' in vert                  # longest detail reach, row 2 col 0
    m = re.search(r'mix\(([0-9.]+), 1\.0, smoothstep\(([0-9.]+) \* reachLong, ([0-9.]+) \* reachLong, r\)\)', vert)
    assert m and float(m.group(1)) == vg.RECORDED_SHARE
    assert float(m.group(2)) == vg.LIFT_START and float(m.group(3)) == vg.LIFT_END
    comp = _components('ROUGH'); table, *_ = go.wave_table(comp)
    assert table[2, 0, 2] == pytest.approx(max(24., 2*np.pi/table[1, 0, 1]*7.), rel=1e-5)


def test_cpu_visual_sea_matches_gpu_mirror_including_far_field():
    comp = _components('ROUGH', seed=7)
    surface = vg.OceanSurface('LOW')
    v, n = surface.sample(comp, 12.3)
    far = np.hypot(v[:, 0], v[:, 2]) > 300.                       # inside the lift ramp and beyond
    pick = np.r_[np.flatnonzero(far)[::5], np.flatnonzero(~far)[::11]]
    cpu_v, cpu_n = vg.visual_sea_detail(v[pick], n[pick], 12.3, components=comp)
    table, recorded, detail, heading, hs = go.wave_table(comp)
    y, normal = go.reference_surface(surface.vertices[pick, 0], surface.vertices[pick, 2], 12.3, table, recorded, detail, heading)
    assert np.max(np.abs(y - cpu_v[:, 1])) < 1e-4 and np.max(np.abs(normal - cpu_n)) < 1e-4


def _recorded(pts, comp, t):
    """Exact linear recorded height and unit normal at pts (same construction as OceanSurface.sample)."""
    w = np.asarray(comp['omega'], float); a = np.asarray(comp['amplitudes'], float); p = np.asarray(comp['phases'], float)
    hd = float(comp['direction_rad']); d = pts[:, 0]*np.cos(hd) + pts[:, 2]*np.sin(hd)
    ph = p[None, :] - d[:, None]*(w*w/9.80665) + w[None, :]*t
    h = np.sum(np.cos(ph)*a, axis=1); s = np.sum(np.sin(ph)*(a*w*w/9.80665), axis=1)
    n = np.c_[-s*np.cos(hd), np.ones_like(s), -s*np.sin(hd)]; n /= np.linalg.norm(n, axis=1)[:, None]
    return np.c_[pts[:, 0], h, pts[:, 2]], n


def test_cpu_visual_sea_slopes_stay_analytic_through_the_lift_ramp():
    comp = _components('MODERATE')
    reach = float(go.wave_table(comp)[0][2, 0, 2])
    pts = np.array([[.4*reach, 0., 30.], [100., 0., .45*reach], [-.6*reach, 0., -.2*reach]])
    _, n = vg.visual_sea_detail(*_recorded(pts, comp, 2.), 2., components=comp)
    for axis in (0, 2):
        lo = pts.copy(); hi = pts.copy(); lo[:, axis] -= 1e-3; hi[:, axis] += 1e-3
        yl = vg.visual_sea_detail(*_recorded(lo, comp, 2.), 2., components=comp)[0][:, 1]
        yh = vg.visual_sea_detail(*_recorded(hi, comp, 2.), 2., components=comp)[0][:, 1]
        np.testing.assert_allclose((yh - yl)/2e-3, -n[:, axis]/n[:, 1], atol=2e-5)


# ---------------------------------------------------------------- A2-07 / whitecaps
def test_calm_has_no_crest_foam_and_rough_highest_keep_monahan_calibration():
    params = {k: go.wave_table_v2(_components(k)) for k in ('CALM', 'MODERATE', 'ROUGH', 'HIGHEST')}
    assert params['CALM']['targets']['whitecap_fraction'] < go.FOAM_MIN_WHITECAP
    assert params['CALM']['foam_threshold'] == -1.
    g = np.linspace(-30, 30, 60); X, Z = np.meshgrid(g, g)
    for name in ('MODERATE', 'ROUGH', 'HIGHEST'):
        p = params[name]; cov = []
        for t in (1.1, 3.7, 6.2):
            d, _, j = go.reference_surface_v2(X.ravel(), Z.ravel(), t, p)
            cov.append(np.mean((j < p['foam_threshold']) & (d[:, 1] > 0)))
        target = p['targets']['whitecap_fraction']
        assert abs(np.mean(cov) - target) <= .10*target + 2e-4, (name, np.mean(cov), target)


def test_streak_gate_in_fragment_shader_opens_for_highest_only():
    frag = (SHADERS / 'ocean_gpu.frag').read_text(encoding='utf-8')
    assert 'float monahan = 3.84e-6 * pow(max(hs, 0.0) / 0.0246, 1.705);' in frag
    m = re.search(r'streakGate = smoothstep\(([0-9.]+), ([0-9.]+), monahan\)', frag)
    lo, hi = float(m.group(1)), float(m.group(2))
    assert lo < go.STREAK_MIN_WHITECAP < hi
    w = {k: go.sea_targets(PRESETS[k].hs_m)['whitecap_fraction'] for k in PRESETS}
    assert w['ROUGH'] <= lo and w['HIGHEST'] >= hi and w['MODERATE'] < lo       # closed ROUGH, open HIGHEST
    assert 'streakLevel * streakGate *' in frag


# ---------------------------------------------------------------- A4-01 wind vs wave frame
def test_whitecap_patch_shape_uses_wave_heading_and_streaks_use_wind():
    frag = (SHADERS / 'ocean_gpu.frag').read_text(encoding='utf-8')
    assert 'vec2 hd = vec2(cos(heading), sin(heading));' in frag
    assert 'fbm(vec2(alongWave * 0.85, acrossWave * 0.20)' in frag          # patch shape: wave frame
    assert 'fbm(vec2(along * 0.045, across * 0.85)' in frag                  # streaks: wind frame
    assert 'vec2 ride = wd * oceanTime' in frag and 'vec2 drift = wd * oceanTime' in frag


# ---------------------------------------------------------------- A2-03 wake origin
def _row(yaw=0.):
    return dict(vessel_surge_m=0., vessel_sway_m=0., vessel_heave_m=0., vessel_roll_rad=0., vessel_pitch_rad=0., vessel_yaw_rad=yaw)


def test_wake_starts_at_the_research_vessel_ii_transom():
    assert vg.RV2_TRANSOM_X_M <= -15. and vg.RV2_STEM_X_M >= 15.
    layers = vg.engineering_wake_layers_ned(_row(), 3., 'MEDIUM')
    for key in ('diverging', 'core'):
        xs = layers[key][0][:, 0]
        assert xs.max() <= -15., (key, xs.max())            # first wake vertex at/behind the transom
    (sv, _), (cv, _) = vg.wake_layers_ned(_row(), 3., 'MEDIUM')
    assert sv[:, 0].max() <= -15. and cv[:, 0].max() <= -15.
    stern, back, side, bow = vg._wake_heading(_row())
    assert stern[0] == pytest.approx(vg.RV2_TRANSOM_X_M) and bow[0] == pytest.approx(vg.RV2_STEM_X_M)


def test_wake_follows_yaw_from_the_transom_and_legacy_hull_keeps_its_constants():
    yaw = np.deg2rad(90.)
    stern, back, side, bow = vg._wake_heading(_row(yaw))
    np.testing.assert_allclose(stern, [0., vg.RV2_TRANSOM_X_M], atol=1e-9)
    np.testing.assert_allclose(back, [0., -1.], atol=1e-9)
    legacy = vg.engineering_wake_layers_ned(_row(), 3., 'MEDIUM', transom_x=vg.LEGACY_TRANSOM_X_M, stem_x=vg.LEGACY_STEM_X_M)
    xs = legacy['diverging'][0][:, 0]
    assert xs.max() <= vg.LEGACY_TRANSOM_X_M + .05 and xs.max() > -11.      # legacy loft: wake aft of x = -8.15
    sv, si, sc = vg.stern_source_foam(3.5)                                   # seeded jitter +-0.18 m about along = 0.04
    assert sv[:, 0].max() <= vg.RV2_TRANSOM_X_M + .2 and sv[:, 0].max() <= -15.
    lv, *_ = vg.stern_source_foam(3.5, transom_x=vg.LEGACY_TRANSOM_X_M)
    assert lv[:, 0].max() <= vg.LEGACY_TRANSOM_X_M + .2


def test_wake_speed_gate_and_classification_unchanged():
    zero = vg.engineering_wake_layers_ned(_row(), .05, 'MEDIUM')
    cruise = vg.engineering_wake_layers_ned(_row(), 4., 'MEDIUM')
    assert zero['gate'] < .05 and cruise['gate'] > .8
    assert zero['classification'] == vg.VISUAL_WAKE_CLASSIFICATION
    assert float(np.ptp(cruise['diverging'][0][:, 0])) > float(np.ptp(zero['diverging'][0][:, 0]))


# ---------------------------------------------------------------- A2-05 recorded speed branch
def test_recorded_forward_speed_never_drives_the_wake():
    # Seakeeping body velocity is recorded as vessel_u_m_s / vessel_v_m_s; it is oscillation about a
    # zero-speed fixture and must not read as forward speed. Legacy keys are not a recorded channel either.
    assert vg.visual_speed_xy(dict(vessel_u_m_s=2.5, vessel_v_m_s=-1.)) == 0.
    assert vg.visual_speed_xy(dict(u_m_s=3., v_m_s=1.)) == 0.
    assert vg.visual_speed_xy({}) == 0.
