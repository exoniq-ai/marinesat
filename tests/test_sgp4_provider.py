from datetime import datetime, timedelta, timezone
import numpy as np
import pytest

pytest.importorskip('sgp4')
from sgp4.api import Satrec
from sgp4.exporter import export_omm
from marine_sat_sim.assets.models import AssetReference
from marine_sat_sim.satellite.sgp4_provider import SGP4Provider

# Vallado verification case 00005, distributed in sgp4 2.25 tests.py/tcppver.out.
L1='1 00005U 58002B   00179.78495062  .00000023  00000-0  28098-4 0  4753'
L2='2 00005  34.2682 348.7242 1859667 331.7664  19.3264 10.82419157413667'
REF=AssetReference(asset_id='orbit.vallado.00005',version='1.0.0',kind='OrbitModel')

@pytest.mark.parametrize('minutes,r,v',[
    (0,[7022.46529266,-1400.08296755,.03995155],[1.893841015,6.405893759,4.534807250]),
    (360,[-7154.03120202,-3783.17682504,-3536.19412294],[4.741887409,-4.151817765,-2.093935425]),
    (720,[-7134.59340119,6531.68641334,3260.27186483],[-4.113793027,-2.911922039,-2.557327851]),
])
def test_vallado_reference_vectors(minutes,r,v):
    p=SGP4Provider.from_tle(L1,L2,REF)
    state=p.state_at(p.epoch_utc+timedelta(minutes=minutes))
    assert state.frame=='TEME'
    # Printed reference precision and Python datetime microsecond truncation.
    np.testing.assert_allclose(state.position_m,np.array(r)*1000,atol=.0001,rtol=0)
    np.testing.assert_allclose(state.velocity_m_s,np.array(v)*1000,atol=.000001,rtol=0)

def test_omm_equivalence_and_metadata_gate():
    fields=export_omm(Satrec.twoline2rv(L1,L2),'VANGUARD TEST')
    tle=SGP4Provider.from_tle(L1,L2,REF);omm=SGP4Provider.from_omm(fields,REF)
    epoch=tle.epoch_utc+timedelta(hours=3)
    np.testing.assert_allclose(tle.state_at(epoch).position_m,omm.state_at(epoch).position_m,atol=.001,rtol=0)
    assert omm.provenance()['orbit_epoch_utc']
    with pytest.raises(ValueError):SGP4Provider.from_omm({**fields,'REF_FRAME':'GCRF'},REF)

def test_checksum_epoch_and_identity_rejection():
    p=SGP4Provider.from_tle(L1,L2,REF)
    with pytest.raises(ValueError):p.state_at(datetime(2020,1,1))
    with pytest.raises(ValueError):SGP4Provider.from_tle(L1[:-1]+'0',L2,REF)
    epoch=p.epoch_utc
    assert p.state_at(epoch)==p.state_at(epoch.astimezone(timezone(timedelta(hours=3))))
