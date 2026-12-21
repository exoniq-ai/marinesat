"""SGP4 tracking, LEO pass, constellation handover, and TLE provenance."""
from datetime import datetime, timezone, timedelta
import numpy as np
import pytest
from marine_sat_sim.locations import resource_root
from marine_sat_sim.application.project import new_project, save_project, load_project
from marine_sat_sim.application.modular import (
    sgp4_composition, constellation_composition, tracking_composition, resolve_tracking, reference_registry)
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.experiments.models import ExperimentDefinition, RunConfiguration, ScenarioDefinition, compile_runs
from marine_sat_sim.satellite.frames import teme_to_pef, julian_date
from marine_sat_sim.satellite.sgp4_provider import SGP4OrbitProvider, parse_tle_catalog, load_tle_satellite
from marine_sat_sim.assets.models import AssetReference, DatasetProvenance
from marine_sat_sim.math.coordinates import geodetic_to_ecef, ecef_to_ned_rotation
from marine_sat_sim.satellite.geo import az_el
from sgp4.propagation import gstime


def test_catalog_parse_and_registered_tle_epoch():
    from pathlib import Path
    text = (resource_root()/'assets/orbit-sgp4/iridium-next.tle.txt').read_text(encoding='ascii')
    tles = parse_tle_catalog(text, DatasetProvenance(classification='PUBLISHED_MODEL', source='Space-Track test'))
    assert len(tles) == 80
    payload = load_tle_satellite(
        reference_registry(),
        AssetReference(asset_id='satellite.iridium-105', version='1.0.0', kind='SatelliteDefinition'))
    assert payload.norad_cat_id == 41921
    assert payload.catalog_sha256 == '1653b17f5fb285ad9b4d9e197fb7c966cd1d3896642e4765ed3909a36a90661a'
    provider = SGP4OrbitProvider.from_tle(payload.tle(), payload.orbit)
    assert provider.epoch_utc.tzinfo is not None
    assert provider.element_type == 'TLE'


def test_teme_pef_ned_azel_matches_independent_geometry():
    from marine_sat_sim.application.modular import reference_registry
    payload = load_tle_satellite(
        reference_registry(),
        AssetReference(asset_id='satellite.iridium-105', version='1.0.0', kind='SatelliteDefinition'))
    provider = SGP4OrbitProvider.from_tle(payload.tle(), payload.orbit)
    state = provider.state_at(provider.epoch_utc)
    assert state.frame == 'TEME'
    r_pef, v_pef, meta = teme_to_pef(state.position_m, state.velocity_m_s, state.epoch_utc)
    gmst = float(gstime(julian_date(state.epoch_utc)))
    c, s = np.cos(gmst), np.sin(gmst)
    rotation = np.array([[c, s, 0.], [-s, c, 0.], [0., 0., 1.]])
    np.testing.assert_allclose(r_pef, rotation @ np.array(state.position_m), atol=1e-8)
    assert meta['frame'] == 'ECEF_PEF_NO_POLAR_MOTION'
    lat, lon, alt = np.deg2rad(36), np.deg2rad(30), 0.
    ground = geodetic_to_ecef(lat, lon, alt)
    delta = ecef_to_ned_rotation(lat, lon) @ (np.array(r_pef) - ground)
    az, el = az_el(delta)
    from marine_sat_sim.satellite.moving import PropagatingObserver
    obs = PropagatingObserver(provider, provider.epoch_utc).observe(lat, lon, alt, t_s=0.)
    assert obs['azimuth_rad'] == pytest.approx(az)
    assert obs['elevation_rad'] == pytest.approx(el)
    assert obs['range_m'] == pytest.approx(float(np.linalg.norm(delta)))
    assert obs['visible'] is (el > 0)
    assert obs['orbit_frame'] == 'TEME'


def test_sgp4_short_run_is_deterministic_and_ignores_geo_longitude(tmp_path):
    p = new_project(); p.duration_s = .04; p.asset_composition = sgp4_composition()
    next(c for c in p.graph.components if c.type == 'satellite').parameters['longitude_deg'] = 50.
    def run():
        return SimulationEngine(p.dt_s, p.duration_s).run(build_scenario(p))
    a = run(); b = run()
    assert a == b
    assert a[-1]['satellite_visible'] is True
    assert a[-1]['satellite_range_m'] < 2e6
    assert a[-1]['norad_cat_id'] == 41921
    assert a[-1]['rf_pointing_loss_unknown'] is True
    assert 'rf_pointing_loss_status' not in a[-1]
    assert 'satellite_teme_x_m' in a[-1]
    path = tmp_path/'sgp4.msatproj'; save_project(p, path)
    q = load_project(path)
    assert q.asset_composition.execution_mode == 'SYNTHETIC_HYDRO_SGP4_REFERENCE'
    q.validate_project(True)
    records = compile_runs(ExperimentDefinition(baseline=RunConfiguration(project=q),
        scenarios=[ScenarioDefinition(duration_s=.04)]))
    assert records[0].scientific_manifest['scientific_classification'] == 'SYNTHETIC_HYDRO_SGP4_REFERENCE'
    assert records[0].scientific_manifest['orbit_epoch_utc'] == q.asset_composition.simulation_start_utc


def test_geo_mode_still_conflicts_on_longitude():
    p = new_project(); p.duration_s = .04; p.asset_composition = tracking_composition()
    next(c for c in p.graph.components if c.type == 'satellite').parameters['longitude_deg'] = 50.
    with pytest.raises(ValueError, match='conflicts'):
        build_scenario(p)


def test_natural_iridium_handover_latches_event_on_same_timestamp_observe():
    target = resolve_tracking(constellation_composition())
    lat, lon = np.deg2rad(36), np.deg2rad(30)
    first = target.observe(lat, lon, 0, t_s=0.)
    assert first['visible'] is True
    assert target.last_decision.event == 'ACQUISITION'
    assert target.last_decision.active_id == 'satellite.iridium-121'
    assert first['tracking_event'] == 1
    same = target.observe(lat, lon, 0, t_s=0.)
    assert same['tracking_event'] == 1
    assert same['active_norad_id'] == first['active_norad_id']
    kept = target.observe(lat, lon, 0, t_s=50.)
    assert target.last_decision.event == 'NONE'
    assert target.last_decision.active_id == 'satellite.iridium-121'
    handed = target.observe(lat, lon, 0, t_s=100.)
    assert target.last_decision.event == 'HANDOVER'
    assert handed['tracking_event'] == 3
    again = target.observe(lat, lon, 0, t_s=100.)
    assert again['tracking_event'] == 3
    assert again['active_norad_id'] == handed['active_norad_id']
    assert target.last_decision.active_id == 'satellite.iridium-118'
    assert target.last_decision.previous_id == 'satellite.iridium-121'
    assert kept['visible'] and handed['visible']
    assert int(first['active_norad_id']) == 42812
    assert int(handed['active_norad_id']) == 42807


def test_azimuth_wrap_is_not_physical_rate():
    from marine_sat_sim.math.rotations import principal_rate
    dt = 0.002
    previous, current = np.pi-0.01, -np.pi+0.01
    naive = (current-previous)/dt
    wrapped = principal_rate(current, previous, dt)
    assert abs(naive) > 1000
    assert wrapped == pytest.approx(10.0, rel=1e-6)
    # Genuine command step of ~1.55 rad in one sample is not a branch-cut wrap.
    step = principal_rate(1.0, -0.55, dt)
    naive_step = (1.0-(-0.55))/dt
    assert step == pytest.approx(naive_step)
    assert abs(step) == pytest.approx(775.0, rel=1e-3)
