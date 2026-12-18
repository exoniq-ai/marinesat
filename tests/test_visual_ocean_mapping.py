import copy
import pytest
from types import SimpleNamespace
from marine_sat_sim.visualization.unreal_ocean import NativeOcean
from marine_sat_sim.application.render_scene_state import default_render_scene_state,to_bridge_message

class Parameters:
    def __init__(self):self.values={}
    def set_scalar_parameter_value(self,key,value):self.values[key]=value
    def set_vector_parameter_value(self,key,value):self.values[key]=value

def ocean():
    u=SimpleNamespace(LinearColor=lambda *v:v,Vector=lambda *v:v)
    result=NativeOcean(u);result.instance=Parameters()
    result.actor=SimpleNamespace(set_actor_location=lambda *args:None)
    return result

def test_visual_ocean_maps_existing_state_without_mutation():
    state=default_render_scene_state();state.update(ocean_hs_m=2.,ocean_tp_s=9.,ocean_heading_rad=.7,
        vessel_linear_velocity_ned=(3.,4.,0.),simulation_time_s=12.)
    message=to_bridge_message(state);before=copy.deepcopy(message)
    visual=ocean();visual.update(message)
    assert message==before
    assert visual.last['Hs']==2. and visual.last['Tp']==9. and visual.last['Heading']==.7
    assert visual.last['Speed']==5. and visual.last['Seconds']==12.
    assert visual.last['scientific_equality'] is False

def test_stationary_speed_and_explicit_visual_review_override():
    state=default_render_scene_state();state['vessel_linear_velocity_ned']=(0.,0.,0.)
    message=to_bridge_message(state);before=copy.deepcopy(message)
    visual=ocean();visual.update(message)
    assert visual.last['Speed']==0.
    visual.update(message,speed_override=4.5)
    assert visual.last['Speed']==4.5 and visual.last['speed_override']==4.5
    assert message==before

def test_horizon_grid_stays_finite_and_dense_around_the_vessel():
    from marine_sat_sim.visualization.unreal_ocean import horizon_radius_cm
    radii = [abs(horizon_radius_cm(i)) for i in range(193)]
    assert radii[0] == pytest.approx(400000.)
    assert radii[96] == pytest.approx(0., abs=1.)
    assert max(radii) == pytest.approx(400000.)
    steps = [abs(radii[i+1] - radii[i]) for i in range(192)]
    assert max(steps) < 16000.
    # The first 62% of each side stays inside the dense 500 m disk.
    assert radii[int(96 - 0.62 * 96)] == pytest.approx(50000., rel=0.02)


def test_foam_decays_on_simulation_time_and_resets_when_scrubbing():
    state=default_render_scene_state();state['vessel_linear_velocity_ned']=(5.,0.,0.)
    state['simulation_time_s']=0.
    visual=ocean();visual.update(to_bridge_message(state))
    state['vessel_linear_velocity_ned']=(0.,0.,0.);state['simulation_time_s']=6.
    visual.update(to_bridge_message(state))
    assert visual.last['Speed']==0. and 1.8<visual.last['WakeSpeed']<1.9
    state['simulation_time_s']=0.;visual.update(to_bridge_message(state))
    assert visual.last['WakeSpeed']==0.
