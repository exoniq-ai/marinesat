import numpy as np
import pytest
from scipy.signal import welch
from marine_sat_sim.advanced import wind as W
from marine_sat_sim.environment.wind.steady import SteadyWind

BASE = SteadyWind(speed_mps=6, direction_rad=np.pi/4)
POS = np.zeros(3)

def test_gain_zero_bit_identical():
    g = W.build(BASE, gain=0.0)
    for t in (0.0, 1.7, 123.456):
        assert g.velocity(t, POS).tobytes() == BASE.velocity(t, POS).tobytes()
    assert g.speed_mps == BASE.speed_mps

def test_gain_zero_with_override_changes_speed():
    g = W.build(BASE, speed_m_s=30.0)
    assert np.isclose(np.linalg.norm(g.velocity(1.0, POS)), 30.0)

def test_variance_matches_amplitudes():
    g = W.build(BASE, speed_m_s=15.0, gain=1.0, seed=3)
    assert g.variance == pytest.approx(np.sum(g.amplitude**2)/2)
    t = np.arange(0, 2**16, 1.0)
    u = np.sum(g.amplitude[:, None]*np.cos(2*np.pi*g.freq_hz[:, None]*t+g.phase[:, None]), axis=0)
    assert np.var(u) == pytest.approx(g.variance, rel=0.25)

def test_welch_psd_within_band():
    g = W.build(BASE, speed_m_s=15.0, gain=1.0, seed=1)
    t = np.arange(0, 2**16, 1.0)
    u = np.sum(g.amplitude[:, None]*np.cos(2*np.pi*g.freq_hz[:, None]*t+g.phase[:, None]), axis=0)
    f, p = welch(u, fs=1.0, nperseg=2048, window='boxcar')
    for lo, hi in ((0.01, 0.03), (0.03, 0.08), (0.08, 0.2)):
        m = (f >= lo) & (f < hi)
        ratio = p[m].mean()/W.froya_psd(f[m], 15.0).mean()
        assert abs(ratio-1) < 0.1

def _series(g, n=2**16):
    t = np.arange(0, n, 1.0)
    return np.sum(g.amplitude[:, None]*np.cos(2*np.pi*g.freq_hz[:, None]*t+g.phase[:, None]), axis=0)

def test_no_repetition_within_a_run():
    g = W.build(BASE, speed_m_s=15.0, gain=1.0, seed=1)
    u = _series(g, 1200)
    u = u-u.mean()
    ac = np.correlate(u, u, mode='full')[len(u)-1:]/np.sum(u*u)
    assert ac.shape[0] == 1200 and np.max(np.abs(ac[200:1200])) < 0.5
    spacing = np.diff(np.sort(g.freq_hz))
    assert not np.allclose(spacing, spacing[0]) and np.all((g.freq_hz >= W.F_MIN_HZ) & (g.freq_hz <= W.F_MAX_HZ))

def test_welch_psd_tracks_spectrum_in_bands_10_percent():
    """Welch PSD averaged over 12 seeds (a single seed has too few components per band for a 10 % claim)."""
    ps = []
    for seed in range(12):
        f, p = welch(_series(W.build(BASE, speed_m_s=12.0, gain=1.0, seed=seed), 2**15), fs=1.0, nperseg=2048, window='boxcar')
        ps.append(p)
    p = np.mean(ps, axis=0)
    for lo, hi in ((0.01, 0.03), (0.03, 0.08), (0.08, 0.2)):
        m = (f >= lo) & (f < hi)
        assert abs(p[m].mean()/W.froya_psd(f[m], 12.0).mean()-1) < 0.1

def test_lowest_band_power_matches_spectrum_over_seeds():
    """0.004-0.01 Hz holds ~3 components: one seed is noisy by construction, the seed ensemble is not."""
    lo, hi, speed = 0.004, 0.01, 12.0
    fs = np.linspace(lo, hi, 2001)
    expected = np.trapezoid(W.froya_psd(fs, speed), fs)
    power = []
    for seed in range(60):
        g = W.build(BASE, speed_m_s=speed, gain=1.0, seed=seed)
        m = (g.freq_hz >= lo) & (g.freq_hz < hi)
        power.append(np.sum(g.amplitude[m]**2)/2)
    assert abs(np.mean(power)/expected-1) < 0.1

def test_variance_matches_half_sum_of_squared_amplitudes():
    g = W.build(BASE, speed_m_s=15.0, gain=1.0, seed=7)
    assert np.var(_series(g)) == pytest.approx(np.sum(g.amplitude**2)/2, rel=0.1)

def test_labels_and_provenance():
    assert W.CLASS_LABELS[W.CLASS_NORMAL].startswith('NORMAL OPERATING (<=20 m/s, SIMULATOR INPUT ENVELOPE')
    assert 'SAILOR 80 kt operational = 41.2 m/s' in W.CLASS_LABELS[W.CLASS_SEVERE]
    assert 'SAILOR 110 kt survival = 56.6 m/s' in W.CLASS_LABELS[W.CLASS_SURVIVAL] and 'tracking not evaluated' in W.CLASS_LABELS[W.CLASS_SURVIVAL]
    assert W.CLASS_LABELS[W.CLASS_OUTSIDE].startswith('OUTSIDE REFERENCE ENVELOPE (> 56.6 m/s)') and 'REFUSED' in W.CLASS_LABELS[W.CLASS_OUTSIDE]
    assert W.build(BASE, speed_m_s=30.0, gain=1.0).model_dump()['validity_class'] == 'SEVERE'
    d = W.build(BASE, speed_m_s=30.0, gain=1.0).metadata()          # labels and citations: outside the identity (S2-4)
    assert d['validity_class'] == 'SEVERE' and d['validity_label'] == W.CLASS_LABELS['SEVERE'] and 'SAILOR' in d['bound_provenance']
    assert d['vessel_forward_speed'] == 'VESSEL FORWARD-SPEED CONTRIBUTION NOT MODELLED'
    p = d['provenance']
    assert 'NOT READ' in p['spectrum_form_and_constants']['standard_text'] and 'secondary' in p['spectrum_form_and_constants']['note']
    assert '1-hour mean at 10 m ASSUMED' in p['u0_definition']['note'] and 'NO averaging-period conversion' in p['u0_definition']['note']
    assert p['spatial_extent']['label'] == 'SINGLE-POINT, LONGITUDINAL ONLY'
    assert 'second-order' in p['lateral_vertical_above_0p5hz']['note'] and W.FORWARD_SPEED_LABEL in p['apparent_wind']['note']
    assert 'mainly' not in str(p)
    with pytest.raises(ValueError, match='SAILOR'):
        W.build(BASE, speed_m_s=60.0)

def test_tracking_limit_region():
    assert W.tracking_region(15.0) == W.NOT_DETERMINED == 'NOT DETERMINED'
    assert W.tracking_region(30.0, 25.0) == W.TRACKING_LIMIT_REGION == 'TRACKING-LIMIT REGION'
    assert W.tracking_region(10.0, 25.0) == W.BELOW_TRACKING_LIMIT
    assert W.tracking_region(25.0, 25.0) == W.BELOW_TRACKING_LIMIT
    assert W.tracking_region(50.0, 25.0) == W.NOT_EVALUATED_CLASS

def test_seed_determinism():
    a = W.build(BASE, gain=1.0, seed=5)
    b = W.build(BASE, gain=1.0, seed=5)
    c = W.build(BASE, gain=1.0, seed=6)
    ts = np.linspace(0, 300, 50)
    ua = [a.gust(t) for t in ts]
    assert ua == [b.gust(t) for t in ts]
    assert ua != [c.gust(t) for t in ts]

def test_pure_function_of_t():
    g = W.build(BASE, gain=1.0, seed=2)
    first = g.velocity(12.5, POS)
    g.velocity(99.0, POS)
    g.velocity(3.0, POS)
    assert g.velocity(12.5, POS).tobytes() == first.tobytes()

def test_validity_class_edges():
    assert W.validity_class(20.0) == W.CLASS_NORMAL
    assert W.validity_class(20.0001) == W.CLASS_SEVERE
    assert W.validity_class(41.2) == W.CLASS_SEVERE
    assert W.validity_class(41.2001) == W.CLASS_SURVIVAL
    assert W.validity_class(56.6) == W.CLASS_SURVIVAL
    assert W.validity_class(56.6001) == W.CLASS_OUTSIDE

def test_build_rejects_invalid():
    with pytest.raises(ValueError):
        W.build(BASE, speed_m_s=56.7)
    W.build(BASE, speed_m_s=56.6)
    for kw in ({'gain': -1.0}, {'z_m': 0.0}, {'n_components': 0}, {'seed': -1}, {'speed_m_s': float('nan')}):
        with pytest.raises(ValueError):
            W.build(BASE, **kw)

def test_model_dump_provenance():
    """model_dump is an identity input (numbers and keys); the labels and citations are metadata() (S2-4)."""
    dump = W.build(BASE, speed_m_s=30.0, gain=1.0).model_dump()
    assert dump['validity_class'] == W.CLASS_SEVERE and dump['gust_model'] == W.GUST_MODEL_ID
    assert not {'stress_label', 'provenance', 'reference_bounds', 'validity_label', 'bound_provenance', 'gust_variance_m2s2'} & set(dump)
    d = W.build(BASE, speed_m_s=30.0, gain=1.0).metadata()
    assert d['validity_class'] == W.CLASS_SEVERE
    assert d['stress_label'] == W.STRESS_LABEL
    p = d['provenance']
    assert p['spectrum_form_and_constants']['label'] == 'LITERATURE — SECONDARY SOURCES'
    assert p['u0_definition']['label'] == 'ASSUMED'
    assert p['lateral_vertical_above_0p5hz']['label'] == 'NOT MODELLED'
    assert p['verification'] == 'SOFTWARE-VERIFIED — NOT PHYSICALLY VALIDATED'
    assert d['reference_bounds']['label'] == 'REFERENCE ONLY — NOT MARINESAT EVIDENCE'
    assert d['gust_variance_m2s2'] == W.build(BASE, speed_m_s=30.0, gain=1.0).variance
    assert W.build(BASE).metadata()['stress_label'] is None

def test_core_attributes_and_columns():
    g = W.build(BASE, gain=1.0)
    assert g.rho_air == BASE.rho_air and g.direction_rad == BASE.direction_rad
    assert isinstance(g.speed_mps, float)
    c = g.columns(10.0)
    assert c['wind_instant_speed_mps'] == pytest.approx(c['wind_mean_speed_mps']+c['wind_gust_mps'])
