import numpy as np
import pytest
from marine_sat_sim.hydrodynamics.source_frequency import (
    PHASE_ABS_FLOOR,frequency_response,phase_eligibility,rao_error_metrics)

def test_terms_counted_once_with_full_coupling():
    m=np.eye(6)*2;a=np.eye(6)*3;b=np.eye(6)*4;c=np.eye(6)*5;v=np.eye(6)*6
    m[0,1]=m[1,0]=.2
    f=np.arange(1,7,dtype=complex);w=.7
    q,_=frequency_response(w,m,a,b,c,f,viscous=v)
    np.testing.assert_allclose((c-w*w*(m+a)+1j*w*(b+v))@q,f,rtol=1e-12,atol=1e-12)
    assert not np.allclose((c-w*w*(m+2*a)+1j*w*(b+2*v))@q,f)

def test_no_implicit_viscous_or_restoring():
    m=np.eye(6);z=np.zeros((6,6));f=np.ones(6)
    q,_=frequency_response(2,m,z,z,z,f)
    np.testing.assert_array_equal(q,-.25*f)
    with pytest.raises(ValueError):frequency_response(0,m,z,z,z,f)

def test_no_silent_complex_coefficients():
    m=np.eye(6);z=np.zeros((6,6));f=np.ones(6)
    with pytest.raises(ValueError):frequency_response(1,m+1j,z,z,z,f)
    with pytest.raises(ValueError):frequency_response(1,m,z,z,z,f,viscous=z+1j)

def test_reference_interpolation_and_no_extrapolation():
    from types import SimpleNamespace
    from marine_sat_sim.hydrodynamics.source_frequency import source_motion_rao
    source=SimpleNamespace(velocities=np.array([0]),frequency=np.array([1.,2.]),
        headings=np.array([0.,np.pi]),motion_amplitude=np.ones((6,2,2,1)),
        motion_phase=np.zeros((6,2,2,1)))
    source.motion_phase[:,:,1,0]=np.pi
    np.testing.assert_allclose(source_motion_rao(source,1,0),np.ones(6))
    np.testing.assert_allclose(source_motion_rao(source,1.5,np.pi/2),np.zeros(6),atol=1e-15)
    np.testing.assert_allclose(source_motion_rao(source,2,2*np.pi),np.ones(6))
    with pytest.raises(ValueError):source_motion_rao(source,.9,0)
    with pytest.raises(ValueError):source_motion_rao(source,1,float('nan'))


def test_phase_mask_declared_before_acceptance_and_excludes_nodes():
    reference=np.array([1+0j,0.2,0.0,1e-6],complex)
    mask,threshold=phase_eligibility(reference)
    assert threshold==pytest.approx(max(PHASE_ABS_FLOOR,0.05*1.0))
    np.testing.assert_array_equal(mask,[True,True,False,False])
    predicted=np.ones((4,6),complex);predicted[:,0]=[1,0.21,0.3,0.4]
    reference=np.ones((4,6),complex)*0.5;reference[:,0]=[1,0.2,0.0,1e-6]
    metrics=rao_error_metrics(predicted,reference,np.ones(4))
    surge=metrics['dofs'][0]
    assert surge['phase_eligible_count']==2
    assert surge['phase_status']=='OK'
    assert surge['maximum_meaningful_phase_error_rad'] is not None
    null=np.zeros((3,6),complex);null[:,0]=[1e-8,2e-8,1.5e-8]
    low=rao_error_metrics(null*1.1,null,np.array([2.,3.,4.]))
    assert low['dofs'][0]['relative_metrics_applicable'] is False
    assert low['dofs'][0]['relative_complex_rms_error'] is None
    assert low['dofs'][0]['phase_status']=='PHASE_NOT_APPLICABLE_LOW_AMPLITUDE'
    assert low['condition_number']['max']==4
    with pytest.raises(ValueError):rao_error_metrics(predicted,reference,np.ones(3))
