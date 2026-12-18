import numpy as np
import pytest
from marine_sat_sim.environment.waves.jonswap import JONSWAP,JONSWAPParameters

@pytest.mark.parametrize('hs',[0,0.5,2,7])
def test_spectral_height(hs):
    wave = JONSWAP(JONSWAPParameters(hs_m=hs,tp_s=7))
    assert wave.hs_estimated == pytest.approx(hs,abs=1e-12)
    assert np.all(wave.spectrum>=0)

def test_reproducibility_peak_and_record():
    a = JONSWAP(JONSWAPParameters(hs_m=2,tp_s=7))
    b = JONSWAP(a.parameters)
    np.testing.assert_array_equal(a.phases,b.phases)
    assert abs(a.omega[np.argmax(a.spectrum)]-2*np.pi/7)<0.03
    # Full grid recurrence eliminates cross-frequency terms for midpoint grid.
    t = np.arange(0,4000,0.2)
    record = np.array([a.elevation(x) for x in t])
    assert 4*np.std(record) == pytest.approx(2,rel=.04)

def test_invalid_grid():
    with pytest.raises(ValueError):
        JONSWAPParameters(hs_m=1,tp_s=7,omega_min=2)
