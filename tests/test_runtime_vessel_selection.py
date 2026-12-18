import copy
import math
import pytest
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.vessel_visual_selection import set_visual, selected_visual, resolve_visual, project_render_state
from marine_sat_sim.application.modular import reference_registry
from marine_sat_sim.assets.models import AssetReference
from marine_sat_sim.experiments.models import ExperimentDefinition, scientific_project
from marine_sat_sim.application.render_scene_state import to_bridge_message, default_render_scene_state
from marine_sat_sim.visualization.vessel_runtime import IDS, VesselVisualManager


class Backend:
    def __init__(self): self.loads=0; self.activations=[]; self.poses=[]; self.visible=None
    def prepare(self): self.loads+=1
    def available(self,identity): return identity in IDS
    def activate(self,identity): self.activations.append(identity); self.visible=identity
    def pose(self,*args): self.poses.append(args)


@pytest.mark.parametrize('identity',IDS)
def test_registry_and_experiment_roundtrip(identity):
    definition=reference_registry().resolve(AssetReference(asset_id=identity,kind='VesselVisualAsset',version=f'{IDS.index(identity)+1}.0.0'))
    assert definition.kind=='VesselVisualAsset'
    experiment=ExperimentDefinition()
    before=copy.deepcopy(scientific_project(experiment.baseline.project))
    set_visual(experiment.baseline.project,identity)
    loaded=ExperimentDefinition.model_validate_json(experiment.model_dump_json())
    assert selected_visual(loaded.baseline.project)==identity
    assert scientific_project(loaded.baseline.project)==before


def test_legacy_and_invalid_selection_fallback_without_rewrite():
    experiment=ExperimentDefinition()
    raw=experiment.model_dump()
    raw['baseline']['project']['display'].pop('unreal_visual_vessel_asset_id',None)
    loaded=ExperimentDefinition.model_validate(raw)
    original=loaded.model_dump()
    assert selected_visual(loaded.baseline.project)==IDS[0]
    assert loaded.model_dump()==original
    assert resolve_visual('missing')==IDS[0]
    assert resolve_visual({'bad':'value'})==IDS[0]


def test_switch_sequence_identical_pose_no_reloads_no_message_mutation():
    backend=Backend(); manager=VesselVisualManager(backend)
    state=default_render_scene_state()
    state.update(vessel_position_ned=(1,2,3),vessel_orientation_rad=(.1,.2,.3))
    for identity in (*IDS,IDS[0]):
        state['visual_vessel_id']=identity
        message=to_bridge_message(state); original=copy.deepcopy(message)
        assert manager.apply(message)==identity
        assert message==original
        assert backend.visible==identity
        manager.apply(message)
    assert backend.loads==1 and backend.activations==[*IDS,IDS[0]]
    assert all(p==backend.poses[0] for p in backend.poses)
    assert manager.last_pose[0]==(100,200,-300)


def test_legacy_bridge_and_invalid_id_fallback():
    manager=VesselVisualManager(Backend())
    message=to_bridge_message(default_render_scene_state())
    message['scene'].pop('visual_vessel_asset_id')
    assert manager.apply(message)==IDS[0]
    message['scene']['visual_vessel_asset_id']='invalid'
    assert manager.apply(message)==IDS[0]
    assert manager.switch_count==1


def test_nonfinite_pose_does_not_switch():
    backend=Backend(); manager=VesselVisualManager(backend)
    message=to_bridge_message(default_render_scene_state())
    message['vessel']['position_ned_m']=[math.nan,0,0]
    with pytest.raises(ValueError):manager.apply(message)
    assert backend.activations==[] and backend.poses==[]


def test_physical_and_hydro_references_remain_independent():
    from marine_sat_sim.assets.models import AssetComposition
    experiment=ExperimentDefinition()
    project=experiment.baseline.project
    project.asset_composition=AssetComposition(assets={
        'VesselDefinition':AssetReference(asset_id='vessel.s175-reference',version='1.0.0',kind='VesselDefinition'),
        'HydrodynamicModel':AssetReference(asset_id='hydro.s175-frequency-domain-reference',version='1.0.0',kind='HydrodynamicModel')})
    # Descriptor-only composition is not promoted to executable time-domain hydro.
    before=project.asset_composition.model_dump()
    for identity in IDS:
        set_visual(project,identity)
        loaded=ExperimentDefinition.model_validate_json(experiment.model_dump_json())
        assert loaded.baseline.project.asset_composition.model_dump()==before
        assert loaded.baseline.project.asset_composition.execution_mode=='DESCRIPTOR_ONLY'


def test_cross_thread_actor_updates_are_rejected():
    from concurrent.futures import ThreadPoolExecutor
    manager=VesselVisualManager(Backend())
    with ThreadPoolExecutor(max_workers=1) as pool:
        with pytest.raises(RuntimeError):
            pool.submit(manager.apply,to_bridge_message(default_render_scene_state())).result()


def test_missing_actor_uses_v1_without_load():
    backend=Backend();backend.available=lambda identity:identity==IDS[0]
    manager=VesselVisualManager(backend)
    message=to_bridge_message(default_render_scene_state())
    message['scene']['visual_vessel_asset_id']=IDS[2]
    assert manager.apply(message)==IDS[0]
    assert manager.last_warning=='MISSING_ACTOR_FALLBACK_V1'
    assert backend.loads==1


def test_visual_selection_leaves_numerical_results_exact():
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    project=new_project();project.duration_s=.02
    baseline=SimulationEngine(.002,.02).run(build_scenario(project))
    for identity in IDS:
        set_visual(project,identity)
        assert SimulationEngine(.002,.02).run(build_scenario(project))==baseline
        state=project_render_state(project,baseline[-1])
        assert to_bridge_message(state)['scene']['visual_vessel_asset_id']==identity
