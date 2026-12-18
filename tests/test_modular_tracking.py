import numpy as np
import pytest
from marine_sat_sim.application.project import new_project,save_project,load_project
from marine_sat_sim.application.modular import tracking_composition,resolve_tracking
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.experiments.models import ExperimentDefinition,RunConfiguration,ScenarioDefinition,compile_runs

def project():
    p=new_project();p.duration_s=.04;p.asset_composition=tracking_composition();return p

def test_reference_drives_existing_loop_deterministically():
    p=project()
    def run():return SimulationEngine(p.dt_s,p.duration_s).run(build_scenario(p))
    a=run();b=run();assert a==b
    assert a[-1]['satellite_range_m']>3e7
    assert np.linalg.norm([a[-1]['satellite_los_'+x] for x in ('north','east','down')])==pytest.approx(1)
    assert a[-1]['rf_pointing_error_rad']==a[-1]['pointing_error_rad']
    legacy=new_project();legacy.duration_s=p.duration_s
    old=SimulationEngine(p.dt_s,p.duration_s).run(build_scenario(legacy))
    assert all(all(row[k]==new[k] for k in row) for row,new in zip(old,a))

def test_modular_save_load_and_experiment_compile(tmp_path):
    p=project();path=tmp_path/'tracking.msatproj';save_project(p,path)
    q=load_project(path);assert q.asset_composition==p.asset_composition
    q.validate_project(True)
    e=ExperimentDefinition(baseline=RunConfiguration(project=q),scenarios=[ScenarioDefinition(duration_s=.04)])
    assert compile_runs(e)[0].project.asset_composition==p.asset_composition

def test_changed_fingerprint_and_conflicting_scalar_rejected():
    p=project();p.asset_composition.asset_fingerprints={}
    with pytest.raises(ValueError,match='fingerprint'):p.validate_project(True)
    p=project();next(c for c in p.graph.components if c.type=='satellite').parameters['longitude_deg']=50.
    with pytest.raises(ValueError,match='conflicts'):build_scenario(p)


def test_reference_only_hydro_cannot_become_executable():
    from marine_sat_sim.application.modular import apply_composition_choice,composition_summary
    p=project()
    with pytest.raises(ValueError,match='REFERENCE_ONLY'):
        apply_composition_choice(p,'HydrodynamicModel','REFERENCE_ONLY:HydrodynamicModel')
    text='\n'.join(composition_summary(p).values())
    assert 'PATH C' in text and 'SYNTHETIC exponential oscillators' in text
    assert p.asset_composition.execution_mode=='SYNTHETIC_HYDRO_GEO_REFERENCE'
