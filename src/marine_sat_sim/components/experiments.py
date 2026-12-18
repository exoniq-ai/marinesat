"""Same-seed installed/candidate comparison using the existing experiment manager."""
import json
import threading
import traceback
from pathlib import Path
from .catalog import assembly_for
from .service import replace
from .bench import compatibility
from marine_sat_sim.experiments.models import ExperimentDefinition,RunConfiguration,ScenarioDefinition,SeedPolicy,ComparisonDefinition
from marine_sat_sim.experiments.store import Store,atomic_json
from marine_sat_sim.experiments.runner import BatchRunner
from marine_sat_sim.experiments.metrics import compare
from marine_sat_sim.experiments.export import export_experiment


class ComponentComparisonJob:
    def __init__(self,project,instance_id,candidate,folder,duration_s=.2,seeds=3):
        assembly=assembly_for(project)
        if instance_id not in ('az_motor','el_motor','gearbox','encoder','imu','current_sensor'):raise ValueError('Select an executable drive or sensor')
        installed=assembly.instances[instance_id]
        if installed.definition_id==candidate.id:raise ValueError('Select a different candidate from the installed component')
        if compatibility(candidate,assembly.slots[installed.slot_id]).state!='COMPATIBLE':
            raise ValueError('Automatic comparison requires a compatible candidate; conditional or unknown data requires review')
        self.project=project.model_copy(deep=True);self.instance_id=instance_id;self.candidate=candidate.model_copy(deep=True)
        self.folder=Path(folder);self.duration_s=duration_s;self.seeds=seeds;self.thread=None;self.runner=None
        self.cancel_event=threading.Event();self.error=None;self.result=None;self.stores=[]
    @property
    def active(self):return self.thread is not None and self.thread.is_alive()
    def start(self):
        if self.active:raise ValueError('Comparison already active')
        self.thread=threading.Thread(target=self.run,daemon=False,name='ComponentComparison');self.thread.start()
    def cancel(self):
        self.cancel_event.set()
        if self.runner:self.runner.cancel(True)
    def run(self):
        try:
            baseline=self.project.model_copy(deep=True);baseline.engineering=assembly_for(baseline).model_copy(deep=True)
            candidate=replace(baseline,self.instance_id,self.candidate,'Frozen common-seed comparison',True)
            values={c.type:c.parameters for c in baseline.graph.components};ocean=values['ocean'];wind=values['wind']
            scenario=ScenarioDefinition(hs_m=ocean['hs_m'],tp_s=ocean['tp_s'],gamma=ocean['gamma'],duration_s=self.duration_s,
                heading_rad=baseline.experiment_overrides.get('scenario.heading_rad',ocean['direction_rad']),wind_speed_m_s=wind['speed'],
                wind_heading_rad=baseline.experiment_overrides.get('scenario.wind_heading_rad',wind['direction']),satellite_longitude_deg=values['satellite']['longitude_deg'])
            for label,project in [('Installed baseline',baseline),('Selected candidate',candidate)]:
                if self.cancel_event.is_set():raise RuntimeError('Comparison cancelled; completed data retained')
                definition=ExperimentDefinition(name=label+' / '+self.instance_id,baseline=RunConfiguration(project=project),scenarios=[scenario],
                    seed_policy=SeedPolicy(mode='REPLICATES',base=int(ocean['seed']),count=self.seeds),notes='Synthetic component software comparison; no monotonic improvement or physical validation claimed')
                store=Store.create(self.folder,definition);self.stores.append(store);self.runner=BatchRunner(store);self.runner.start();self.runner.thread.join()
                if self.runner.error:raise RuntimeError(self.runner.error)
                if any(r.status!='COMPLETED' for r in store.records()):raise RuntimeError('Incomplete comparison; inspect run manifests')
            left,right=self.stores;a=left.records();b=right.records();metrics={**left.metrics(),**right.metrics()}
            comparisons=[];axis='el' if self.instance_id=='el_motor' else 'az'
            for key in (f'{axis}_motor_current_A__rms',f'{axis}_motor_current_A__abs_peak',f'{axis}_motor_torque_Nm__rms',f'{axis}_motor_torque_Nm__abs_peak',
                        f'controller_{axis}_error_rad__rms','pointing_error_deg__rms','pointing_error_deg__abs_peak',f'{axis}_electrical_energy'):
                comparisons.append(compare(a+b,metrics,ComparisonDefinition(baseline_hash=a[0].configuration_hash,candidate_hash=b[0].configuration_hash,metric_id=key)))
            wave_equal=True;different=False
            for r,s in zip(a,b):
                ra=left.rows(r);rb=right.rows(s);wavekeys=[k for k in ra[0] if k.startswith('wave_')]
                wave_equal &= len(ra)==len(rb) and all(x[k]==y[k] for x,y in zip(ra,rb) for k in wavekeys)
                different |= any(x[f'{axis}_motor_current_A']!=y[f'{axis}_motor_current_A'] for x,y in zip(ra,rb))
            output=self.folder/('comparison-'+left.experiment.id);output.mkdir(parents=True,exist_ok=False)
            self.result=dict(baseline_experiment=left.experiment.id,candidate_experiment=right.experiment.id,instance_id=self.instance_id,
                baseline_definition=baseline.engineering.instances[self.instance_id].definition_id,candidate_definition=self.candidate.id,
                same_seed_wave_channels_exact=bool(wave_equal),dependent_current_changed=bool(different),comparisons=comparisons,
                physical_validation='PENDING',visual_fidelity='OPEN')
            from .bench import configuration_differences
            from marine_sat_sim.engineering.importer import import_project
            self.result['configuration_differences']=configuration_differences(baseline,candidate)
            self.result['physics_identity_changed']=import_project(baseline).physics_identity!=import_project(candidate).physics_identity
            atomic_json(output/'comparison.json',self.result)
            export_experiment(left,output/'baseline_export');export_experiment(right,output/'candidate_export')
            self.result['output']=str(output)
        except Exception:self.error=traceback.format_exc()
