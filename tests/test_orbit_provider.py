"""Deterministic SGP4 TLE/OMM tests. TEME is not labelled ECI/GCRF."""
from datetime import datetime, timezone, timedelta
import numpy as np
import pytest
from marine_sat_sim.assets.models import AssetReference, DatasetProvenance
from marine_sat_sim.satellite.sgp4_provider import SGP4OrbitProvider, TwoLineElement, OrbitMeanMotion
from marine_sat_sim.satellite.frames import teme_to_pef
from marine_sat_sim.satellite.moving import PropagatingObserver

# Vallado / Celestrak SGP4 verification TLE (satellite 00005).
LINE1='1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753'
LINE2='2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667'
SOURCE=AssetReference(asset_id='orbit.sgp4-test',version='1.0.0',kind='OrbitModel')
PROVENANCE=DatasetProvenance(classification='PUBLISHED_MODEL',source='Vallado SGP4 verification TLE 00005')


def tle():
    return TwoLineElement(name='Vanguard 1',line1=LINE1,line2=LINE2,provenance=PROVENANCE)


def test_tle_epoch_teme_and_not_eci():
    provider=SGP4OrbitProvider.from_tle(tle(),SOURCE)
    state=provider.state_at(provider.epoch_utc)
    assert state.frame=='TEME'
    assert state.frame!='ECI' and state.frame!='GCRF'
    # Pinned sgp4==2.25 TEME metres at the TLE epoch (not a GCRF/ITRF value).
    expected=np.array([7022.465292664048,-1400.082967553613,0.0399515541243295])*1000
    np.testing.assert_allclose(state.position_m,expected,rtol=0,atol=1e-4)


def test_omm_round_trip_same_epoch():
    provider=SGP4OrbitProvider.from_tle(tle(),SOURCE)
    omm=OrbitMeanMotion(object_id='00005',epoch_utc=provider.epoch_utc,inclination_deg=34.2682,
        ra_of_asc_node_deg=348.7242,eccentricity=0.1859667,arg_of_pericenter_deg=331.7664,
        mean_anomaly_deg=19.3264,mean_motion_rev_per_day=10.82419157,bstar=0.000028098,
        norad_cat_id=5,provenance=PROVENANCE)
    other=SGP4OrbitProvider.from_omm(omm,SOURCE)
    a=np.array(provider.state_at(provider.epoch_utc).position_m)
    b=np.array(other.state_at(provider.epoch_utc).position_m)
    np.testing.assert_allclose(a,b,rtol=1e-6,atol=50.)


def test_pef_rotation_is_not_identity_and_preserves_radius():
    provider=SGP4OrbitProvider.from_tle(tle(),SOURCE)
    state=provider.state_at(provider.epoch_utc)
    r,v,meta=teme_to_pef(state.position_m,state.velocity_m_s,state.epoch_utc)
    assert meta['frame']=='ECEF_PEF_NO_POLAR_MOTION'
    assert meta['teme_is_not_gcrf'] is True
    assert meta['polar_motion']=='NOT_MODELED'
    np.testing.assert_allclose(np.linalg.norm(r),np.linalg.norm(state.position_m),rtol=0,atol=1e-8)
    assert not np.allclose(r,state.position_m)


def test_naive_datetime_rejected_and_moving_observer_range_positive():
    provider=SGP4OrbitProvider.from_tle(tle(),SOURCE)
    with pytest.raises(ValueError,match='Timezone-aware'):
        provider.state_at(datetime(2000,6,27,18,50,19))
    observer=PropagatingObserver(provider,provider.epoch_utc)
    here=observer.observe(0.,0.,0.,t_s=0.)
    later=observer.observe(0.,0.,0.,t_s=60.)
    assert here['range_m']>1e6 and later['range_m']>1e6
    assert here['fidelity']=='SGP4_TEME_TO_PEF_NO_POLAR_MOTION'
    assert later['orbit_frame']=='TEME'
    # 60 s of LEO-class motion changes geometry.
    assert abs(later['azimuth_rad']-here['azimuth_rad'])+abs(later['range_m']-here['range_m'])>1.
