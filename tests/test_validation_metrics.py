import numpy as np
import pytest
from marine_sat_sim.experiments.validation_metrics import compare_series,compare_rao,validation_record

def test_analytic_sine_and_psd_energy():
    t=np.arange(1000)/100;y=2*np.sin(2*np.pi*5*t)
    m=compare_series(t,y,y)
    assert m['rmse']==0 and m['r_squared']==1
    assert m['predicted_rms']==pytest.approx(np.sqrt(2))
    assert m['predicted_dominant_frequency_hz']==pytest.approx(5)
    df=m['psd_frequency_hz'][1]
    assert sum(m['predicted_psd'])*df==pytest.approx(2)

def test_constant_reference_is_undefined_not_perfect():
    m=compare_series([0,1,2],[2,2,2],[1,1,1])
    assert m['rmse']==1 and m['r_squared'] is None and m['nrmse_range'] is None
    assert m['reference_dominant_frequency_hz'] is None

def test_no_hidden_alignment_or_resampling():
    with pytest.raises(ValueError):compare_series([0,1,3],[1,2,3],[1,2,3])
    with pytest.raises(ValueError):compare_series([0,1],[1,2,3],[1,2,3])
    with pytest.raises(ValueError):compare_series([0,1],[1,float('nan')],[1,2])

def test_phase_wrap_and_zero_amplitude():
    m=compare_rao([np.exp(1j*np.deg2rad(-179)),0],[np.exp(1j*np.deg2rad(179)),1])
    assert m['phase_error_rad'][0]==pytest.approx(np.deg2rad(2))
    assert m['phase_error_rad'][1] is None

def test_missing_benchmark_never_passes():
    for level in range(6):
        r=validation_record(level)
        assert r['status']=='NOT_EVALUATED_MISSING_DATA' and not r['accepted']
    assert not validation_record(0,metrics={'rmse':0})['accepted']
