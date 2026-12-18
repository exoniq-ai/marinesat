"""Engineering ocean v2, wind instrument, command search, quick access and workspace store."""
import math

import numpy as np
import pytest

from marine_sat_sim.application.service import replay_wave_components
from marine_sat_sim.application.sea_presets import PRESETS
from marine_sat_sim.visualization.gpu_ocean import (
    reference_surface, reference_surface_v2, sea_targets, wave_table, wave_table_v2)
from marine_sat_sim.visualization import wind_instrument as wi


def _components(name):
    p = PRESETS[name]
    return replay_wave_components({'configuration': {'waves': dict(hs_m=p.hs_m, tp_s=p.tp_s, gamma=3.3, bins=128, seed=42,
                                                                     direction_rad=0., omega_min=.2, omega_max=4.)}})


# ---------------------------------------------------------------- ocean v2
def test_v2_keeps_existing_layers_bit_identical():
    comp = _components('ROUGH')
    base, recorded, detail, heading, hs = wave_table(comp)
    v2 = wave_table_v2(comp)
    assert np.array_equal(v2['table'][0, :base.shape[1]], base[0]) and np.array_equal(v2['table'][1, :base.shape[1]], base[1])
    assert np.array_equal(v2['table'][2, :base.shape[1], :3], base[2, :, :3])
    # Old reference surface still reproduces the old GPU path from the same rows.
    x = np.linspace(-40, 40, 9); z = np.linspace(-30, 30, 9)
    y_old, _ = reference_surface(x, z, 4.2, base, recorded, detail, heading)
    assert np.all(np.isfinite(y_old))


def test_sea_targets_follow_documented_formulas():
    t = sea_targets(2.5)
    u = math.sqrt(2.5/0.0246)
    assert t['u_equivalent_m_s'] == pytest.approx(u)
    assert t['whitecap_fraction'] == pytest.approx(3.84e-6*u**3.41)
    assert t['cox_munk_slope2'] == pytest.approx(0.003 + 5.12e-3*u)
    assert sea_targets(0.)['whitecap_fraction'] == 0.


def _coverage(params, times=(1.1, 3.7, 6.2)):
    g = np.linspace(-30, 30, 60); X, Z = np.meshgrid(g, g); cov = []
    for t in times:
        d, n, j = reference_surface_v2(X.ravel(), Z.ravel(), t, params)
        cov.append(np.mean((j < params['foam_threshold']) & (d[:, 1] > 0)))
        assert np.all(np.isfinite(d)) and np.all(np.abs(np.linalg.norm(n, axis=1) - 1) < 1e-9)
    return float(np.mean(cov))


def test_whitecaps_increase_with_sea_state_and_calm_has_almost_none():
    params = {k: wave_table_v2(_components(k)) for k in PRESETS}
    cov = {k: _coverage(p) for k, p in params.items()}
    assert cov['CALM'] < 0.002
    assert cov['CALM'] <= cov['MODERATE'] <= cov['ROUGH'] <= cov['HIGHEST']
    assert cov['HIGHEST'] > 3*max(cov['MODERATE'], 1e-4)
    chops = [params[k]['chop'] for k in ('CALM', 'MODERATE', 'ROUGH', 'HIGHEST')]
    assert chops == sorted(chops) and chops[-1] <= .8
    # Gerstner bound: sum(q*k*a) = chop < 1 -> the surface never folds (no loops).
    for p in params.values():
        t = p['table']
        ka = np.sum(t[1, :p['detail'], 1]*t[1, :p['detail'], 0]) + np.sum(t[3, :p['short'], 1]*t[3, :p['short'], 0])
        assert p['q']*ka == pytest.approx(p['chop'], rel=1e-5)


def test_rough_sea_is_steeper_and_higher_than_calm():
    calm, rough = wave_table_v2(_components('CALM')), wave_table_v2(_components('ROUGH'))
    g = np.linspace(-40, 40, 50); X, Z = np.meshgrid(g, g)
    dc, nc, _ = reference_surface_v2(X.ravel(), Z.ravel(), 5., calm)
    dr, nr, _ = reference_surface_v2(X.ravel(), Z.ravel(), 5., rough)
    assert np.ptp(dr[:, 1]) > 3*np.ptp(dc[:, 1])
    assert np.mean(1 - nr[:, 1]) > 2*np.mean(1 - nc[:, 1])
    assert rough['slope2_geometry'] > calm['slope2_geometry']


# ---------------------------------------------------------------- wind instrument
def test_rotor_rate_and_smooth_spin_up_and_run_down():
    assert wi.rotor_rate(0.) == 0. and wi.rotor_rate(10.) == pytest.approx(2*wi.rotor_rate(5.))
    rate, rates = 0., []
    for _ in range(600):                      # 10 s at 60 fps, 8 m/s
        rate = wi.step_rotor(rate, 8., 1/60); rates.append(rate)
    steps = np.diff(rates)
    assert np.all(steps >= -1e-12) and rates[-1] == pytest.approx(wi.rotor_rate(8.), rel=1e-3)
    assert np.max(steps) < .1*wi.rotor_rate(8.)          # no jump: spread over many frames
    for _ in range(60*10):                    # wind drops to zero: smooth run-down
        rate = wi.step_rotor(rate, 0., 1/60)
    assert rate < .05*wi.rotor_rate(8.)


def test_vane_takes_shortest_path_and_never_teleports():
    angle = 350.; history = [angle]
    for _ in range(240):
        angle = wi.step_vane(angle, 10., 1/60); history.append(angle)
    unwrapped = np.array(history)
    assert np.all(np.diff(unwrapped) >= -1e-9)        # 350 -> 370 (= 10), never back through 180
    assert unwrapped[-1] % 360 == pytest.approx(10., abs=.05)
    assert np.max(np.abs(np.diff(unwrapped))) < 1.
    assert wi.shortest_delta_deg(359., 1.) == pytest.approx(2.)
    for heading in (0., 90., 180., 270.):
        assert wi.relative_from_deg(225., heading) == pytest.approx((225. - heading) % 360.)


def test_true_wind_direction_conventions():
    assert wi.wind_from_deg(math.radians(45.)) == pytest.approx(225.)
    assert math.degrees(wi.toward_rad(225.)) % 360 == pytest.approx(45.)
    for d in (0., 90., 180., 270., 359.):
        assert wi.wind_from_deg(wi.toward_rad(d)) == pytest.approx(d % 360., abs=1e-9)


def test_wind_instrument_geometry_is_engineering_detail_not_placeholder():
    parts = wi.instrument_parts()
    for key in ('anemometer_static', 'anemometer_rotor', 'vane_static', 'vane_rotor', 'anemometer_disc'):
        v, n, i = parts[key]
        assert len(v) == len(n) and i.max() < len(v) and np.all(np.isfinite(v))
        assert np.allclose(np.linalg.norm(n, axis=1), 1., atol=1e-4)
    rotor = parts['anemometer_rotor'][0]
    assert np.ptp(rotor[:, 0]) > 2*wi.ARM_RADIUS_M*.9          # three arms with cups
    assert len(parts['anemometer_static'][2]) > 300 and len(parts['vane_rotor'][2]) > 100
    assert 'NOT OEM CAD' in parts['classification'] and 'TRUE WIND' in parts['classification']


# ---------------------------------------------------------------- command search / quick access / workspace
@pytest.fixture()
def qt(monkeypatch, tmp_path):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    monkeypatch.setenv('MARINESAT_SETTINGS_PATH', str(tmp_path/'settings.ini'))
    from PySide6.QtWidgets import QApplication
    return QApplication.instance() or QApplication([])


def _registry():
    from marine_sat_sim.gui.commands import CommandRegistry
    reg = CommandRegistry(); hits = []
    for cid, title, path, kind, aliases in [
        ('showcase', 'Showcase: Rough sea + Course change + Antenna tracking', 'Scenario > Showcase', 'EXECUTE', ('demo', 'rough', 'course', 'change', 'tracking', 'antenna')),
        ('sea.rough', 'Rough sea (Hs 2.5 m / Tp 9 s)', 'Scenario > Sea State > Rough', 'SELECT', ('sea state',)),
        ('sea.calm', 'Calm sea (Hs 0.25 m / Tp 5 s)', 'Scenario > Sea State > Calm', 'SELECT', ('sea state',)),
        ('maneuver.port', 'Port turn (prescribed heading)', 'Vessel > Maneuver > Port turn', 'SELECT', ('maneuver', 'turn')),
        ('maneuver.course_change', 'Course change (prescribed heading)', 'Vessel > Maneuver > Course change', 'SELECT', ('maneuver', 'turn')),
        ('camera.antenna_tracking', 'Antenna tracking view', 'View > Camera > Antenna tracking view', 'SELECT', ('camera',)),
        ('view.fit_antenna', 'Fit antenna', 'View > Fit Antenna', 'EXECUTE', ('dish',)),
        ('components.library', 'Component Library / Catalog', 'Components > Library', 'TAB', ('motor', 'encoder', 'imu', 'dish')),
        ('export.csv', 'Export CSV + metadata…', 'Analysis > Export > CSV', 'EXECUTE', ()),
        ('wind.apply', 'Apply wind', 'Scenario > Wind > Apply', 'EXECUTE', ()),
        ('sim.run', 'Run', 'Simulation > Run', 'EXECUTE', ('start',))]:
        reg.add(cid, title, path, kind, lambda c=cid: hits.append(c), aliases)
    return reg, hits


def test_fuzzy_search_finds_showcase_turns_and_aliases(qt):
    reg, hits = _registry()
    assert reg.search('rough course tracking')[0].id == 'showcase'
    assert reg.search('showcase')[0].id == 'showcase'
    assert reg.search('rough')[0].id == 'sea.rough'
    turn = [c.id for c in reg.search('turn')]
    assert 'maneuver.port' in turn and 'maneuver.course_change' in turn
    antenna = [c.id for c in reg.search('antenna')]
    assert {'camera.antenna_tracking', 'view.fit_antenna', 'components.library'} <= set(antenna)
    assert reg.search('trackng')[0].id in ('camera.antenna_tracking', 'showcase')   # subsequence/typo tolerance
    assert [c.id for c in reg.search('motor')] == ['components.library']
    assert reg.search('zzqx') == []
    reg.run('sea.rough'); assert hits == ['sea.rough']


def test_quick_access_add_remove_reorder_and_persistence(qt, tmp_path):
    from marine_sat_sim.gui.commands import QuickAccess
    from marine_sat_sim.gui.workspace import SettingsStore
    from PySide6.QtWidgets import QMainWindow
    reg, hits = _registry(); host = QMainWindow(); host.message = lambda *a: None
    store = SettingsStore(str(tmp_path/'qa.ini'))
    qa = QuickAccess(host, reg, store)
    assert qa.ids == ['sim.run', 'showcase', 'camera.antenna_tracking', 'sea.rough']   # defaults that exist
    qa.add('export.csv'); qa.remove('sim.run'); qa.move('export.csv', -3)
    assert qa.ids == ['export.csv', 'showcase', 'camera.antenna_tracking', 'sea.rough']
    reopened = QuickAccess(host, reg, SettingsStore(str(tmp_path/'qa.ini')))
    assert reopened.ids == qa.ids
    names = [a.text() for a in reopened.toolbar.actions() if a.text()]
    assert names[0].startswith('Export CSV') and names[-1] == 'Customize…'
    reopened.run('showcase'); assert hits == ['showcase']
    reopened.reset(); assert reopened.ids[0] == 'sim.run'


def test_settings_store_round_trip(qt, tmp_path):
    from marine_sat_sim.gui.workspace import SettingsStore
    store = SettingsStore(str(tmp_path/'ws.ini'))
    store.set('workspaces', {'Mine': {'tab': 3, 'toolbar_order': ['runToolbar']}})
    assert SettingsStore(str(tmp_path/'ws.ini')).get('workspaces') == {'Mine': {'tab': 3, 'toolbar_order': ['runToolbar']}}
    assert store.get('missing', 'x') == 'x'
