import copy
import numpy as np
import pytest
from marine_sat_sim.application.scene import scene_snapshot
from marine_sat_sim.application.service import replay_wave_components
from marine_sat_sim.application.visual_geometry import OceanSurface, visual_sea_detail
from marine_sat_sim.visualization.antenna_reference import antenna_references


@pytest.mark.parametrize('az,el,roll,pitch,yaw',[(0,0,0,0,0),(.7,.4,.1,-.2,.3),(-1.2,1.1,-.3,.25,2.1)])
def test_aperture_direction_matches_recorded_frame(az,el,roll,pitch,yaw):
    row=dict(vessel_surge_m=3.,vessel_sway_m=-2.,vessel_heave_m=.7,
             vessel_roll_rad=roll,vessel_pitch_rad=pitch,vessel_yaw_rad=yaw,
             antenna_azimuth_rad=az,antenna_elevation_rad=el,
             target_azimuth_rad=.9,target_elevation_rad=.6)
    before=copy.deepcopy(row)
    ref=antenna_references(row,[2.,8.55,3.]);truth=scene_snapshot(row)
    np.testing.assert_allclose(ref['boresight_world_direction'],truth['boresight'],atol=1e-12)
    np.testing.assert_allclose(ref['true_los_world_direction'],truth['target'],atol=1e-12)
    np.testing.assert_allclose(ref['feed_world'],ref['focal_world'])
    delta=np.array(ref['feed_world'])-ref['dish_center_world']
    np.testing.assert_allclose(delta,.45*np.array(truth['boresight']),atol=1e-12)
    assert row==before


def test_visual_sea_calm_and_analytic_normals():
    waves=replay_wave_components({'configuration':{'waves':dict(hs_m=1.,tp_s=7.,bins=128,seed=42)}})
    # Remove input slope to isolate the new field's analytic derivatives.
    points=np.array([[3.,0.,4.],[21.,0.,-13.],[150.,0.,20.]])
    normals=np.tile([0.,1.,0.],(3,1))
    v,n=visual_sea_detail(points,normals,2.,components=waves)
    for axis in (0,2):
        lo=points.copy();hi=points.copy();lo[:,axis]-=1e-4;hi[:,axis]+=1e-4
        numerical=(visual_sea_detail(hi,normals,2.,components=waves)[0][:,1]-visual_sea_detail(lo,normals,2.,components=waves)[0][:,1])/2e-4
        np.testing.assert_allclose(numerical,-n[:,axis]/n[:,1],atol=1e-7)
    waves['amplitudes']=np.zeros_like(waves['amplitudes'])
    calm,cn=visual_sea_detail(points,normals,40.,components=waves)
    np.testing.assert_array_equal(calm,points)
    np.testing.assert_array_equal(cn,normals)
