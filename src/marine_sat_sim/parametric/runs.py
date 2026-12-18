"""Opt-in reproducible runs using the existing engine. Never overwrite evidence."""
import csv
import hashlib
import json
import platform
from datetime import datetime,timezone
from uuid import uuid4
from pathlib import Path
import numpy as np
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.application.service import telemetry
from .assembly import compile_configuration, compatibility
from .models import SimulationConfiguration, ComparisonResult, canonical, digest


def file_hash(path):
    with Path(path).open('rb') as stream:
        return hashlib.file_digest(stream, 'sha256').hexdigest()


def save_configuration(config, path):
    """Exclusive creation avoids accidentally replacing a recorded configuration."""
    config = SimulationConfiguration.model_validate_json(config.model_dump_json())
    with Path(path).open('x', encoding='utf-8') as stream:
        stream.write(canonical(config))


def load_configuration(path):
    return SimulationConfiguration.model_validate_json(Path(path).read_text(encoding='utf-8'))


def source_hashes():
    root = Path(__file__).resolve().parents[1]
    return {p.relative_to(root).as_posix():file_hash(p) for p in sorted(root.rglob('*.py'))}


def dataset_hashes(scenario):
    """Hash actual generated coefficients, not just descriptive metadata."""
    from dataclasses import fields
    result={}
    for field in fields(scenario.dataset):
        value=getattr(scenario.dataset,field.name)
        if isinstance(value,np.ndarray):
            value=np.ascontiguousarray(value.astype(value.dtype.newbyteorder('<')))
            result[field.name]=dict(shape=list(value.shape),dtype=value.dtype.str,
                sha256=hashlib.sha256(value.tobytes()).hexdigest())
    return result


def seal_legacy_run(folder, project, metadata, scenario=None):
    """Add evidence to a newly created GUI/batch run, without changing physics."""
    from marine_sat_sim.experiments.models import scientific_project
    folder=Path(folder)
    data=dict(schema_version=1,configuration_type='LEGACY_PROJECT_CAPTURE',
        run_id=folder.name,timestamp_utc=datetime.now(timezone.utc).isoformat(),code_revision=metadata.get('git_commit'),
        configuration_sha256=digest(project),scientific_fingerprint=digest(scientific_project(project)),
        project=project.model_dump(mode='json'),scientific_project=scientific_project(project),
        effective_model_inputs=metadata.get('configuration'),source_sha256=source_hashes(),
        state=metadata['run_state'],python=platform.python_version(),numpy=np.__version__,
        validation='NOT_PHYSICALLY_VALIDATED',baseline_verification='NOT_RUN_FOR_THIS_CONFIGURATION',
        outputs={p.name:file_hash(p) for p in folder.iterdir() if p.is_file()})
    from marine_sat_sim.components.catalog import assembly_for
    data['component_assembly']=assembly_for(project).model_dump(mode='json')
    data['legacy_component_version_policy']='Existing revision field; original schema unchanged'
    data['parameter_provenance_policy']='Effective overrides are CONFIGURED, catalog origins apply to declared catalog values only'
    if 'identities' in metadata:data['identities']=metadata['identities']
    if scenario is not None:data['generated_hydrodynamic_dataset']=dataset_hashes(scenario)
    with (folder/'evidence_manifest.json').open('x',encoding='utf-8') as stream:stream.write(canonical(data))
    with (folder/'evidence_manifest.sha256').open('x',encoding='ascii') as stream:
        stream.write(file_hash(folder/'evidence_manifest.json'))


def run_configuration(config, folder, scenario=None):
    """Each run owns a new directory; configuration is saved BEFORE execution.

    scenario, when provided, is the single ExperimentCompiler result. This function
    does not bind a second time.
    """
    config = SimulationConfiguration.model_validate_json(config.model_dump_json())
    folder = Path(folder)
    if scenario is None:
        scenario = compile_configuration(config)
    folder.mkdir(parents=True, exist_ok=False)
    save_configuration(config, folder/'configuration.json')
    manifest = dict(schema_version=1, run_id=str(uuid4()),timestamp_utc=datetime.now(timezone.utc).isoformat(),
        identities=config.identity_metadata(),
        code_revision=None,state='RUNNING', configuration_sha256=config.configuration_hash,
        scientific_fingerprint=config.scientific_fingerprint, source_sha256=source_hashes(),
        python=platform.python_version(), numpy=np.__version__,
        compatibility=compatibility(config).model_dump(mode='json'),
        validation='NOT_PHYSICALLY_VALIDATED', baseline_verification='NOT_RUN_FOR_THIS_CONFIGURATION',
        provenance='See configuration.json: every active component parameter has explicit provenance',
        solver=config.solver.model_dump(mode='json'), sensors=config.sensors.model_dump(mode='json'),
        epoch_utc=config.epoch_utc.isoformat(), initial_state=config.initial_state,
        effective_model_inputs=scenario.configuration(), outputs={})
    manifest['components']={role:dict(id=d.id,version=d.version,parameter_provenance={k:v.model_dump(mode='json')
        for k,v in d.parameter_provenance.items()}) for role,d in config.components.items()}
    manifest['controller_settings']=config.components['controller'].parameter_set.values()
    manifest['wave_seed']=scenario.waves.parameters.seed
    manifest['generated_hydrodynamic_dataset']=dataset_hashes(scenario)
    try:
        from marine_sat_sim.application.modular import reference_registry
        from .assembly import register_components
        registry=register_components(reference_registry(),config)
        manifest['asset_descriptors']=[d.model_dump(mode='json') for d in registry.definitions()]
        manifest['asset_inventory_scope']='Descriptor inventory, not a claim that every listed asset executes'
        manifest['selected_asset_references']=config.project.asset_composition.model_dump(mode='json') if config.project.asset_composition else {}
        from marine_sat_sim.assets.models import AssetReference
        manifest['asset_payload_status']={str(d.key):registry.payload_status(
            AssetReference(asset_id=d.asset_id,version=d.version,kind=d.kind)) for d in registry.definitions()}
        class Observed:
            initial_state=scenario.initial_state
            derivatives=scenario.derivatives
            project=scenario.project
            sample_and_control=scenario.sample_and_control

            def observe(self, t, state):
                row=telemetry(scenario.observe(t,state))
                row.update(controller_az_command_V=float(scenario.commands[0]),
                           controller_el_command_V=float(scenario.commands[1]))
                return row
        rows=SimulationEngine(config.solver.dt_s,config.solver.duration_s).run(Observed())
        if config.output_channels and set(config.output_channels)-set(rows[0]):
            raise ValueError('Unknown requested output channels')
        # Retain all raw channels even if a display subset was requested.
        with (folder/'results.csv').open('x',newline='',encoding='utf-8') as stream:
            writer=csv.DictWriter(stream,fieldnames=list(rows[0]));writer.writeheader();writer.writerows(rows)
        with (folder/'metadata.json').open('x',encoding='utf-8') as stream:
            stream.write(canonical(dict(configuration=scenario.configuration(),
                identities=config.identity_metadata(),
                project_snapshot=config.project.model_dump(mode='json'),
                next8_configuration=config.model_dump(mode='json'),
                wave_components=dict(omega=scenario.waves.omega.tolist(),amplitudes=scenario.waves.amplitudes.tolist(),
                    phases=scenario.waves.phases.tolist(),direction_rad=scenario.waves.parameters.direction_rad))))
        manifest.update(state='COMPLETED',samples=len(rows),channels=list(rows[0]))
        return rows
    except Exception as exc:
        manifest.update(state='FAILED',error=type(exc).__name__+': '+str(exc))
        raise
    finally:
        manifest['outputs']={p.name:file_hash(p) for p in folder.iterdir() if p.is_file()}
        with (folder/'manifest.json').open('x',encoding='utf-8') as stream:
            stream.write(canonical(manifest))
        with (folder/'manifest.sha256').open('x',encoding='ascii') as stream:
            stream.write(file_hash(folder/'manifest.json'))


def verify_run(folder):
    folder=Path(folder)
    if file_hash(folder/'manifest.json')!=(folder/'manifest.sha256').read_text(encoding='ascii'):
        raise ValueError('Manifest integrity mismatch')
    manifest=json.loads((folder/'manifest.json').read_text(encoding='utf-8'))
    for name,expected in manifest['outputs'].items():
        if Path(name).name != name: raise ValueError('Unsafe output path')
        if file_hash(folder/name)!=expected: raise ValueError('Output integrity mismatch: '+name)
    config=load_configuration(folder/'configuration.json')
    if config.configuration_hash!=manifest['configuration_sha256']:raise ValueError('Configuration mismatch')
    from marine_sat_sim.engineering.identity import verify_identities
    if 'identities' in manifest:verify_identities(manifest['identities'],config.identity_metadata())
    return manifest


def configuration_diff(before, after, prefix=''):
    if isinstance(before,dict) and isinstance(after,dict):
        return [d for k in sorted(before.keys()|after.keys()) for d in
                configuration_diff(before.get(k),after.get(k),prefix+'.'+k if prefix else k)]
    return [] if before==after else [dict(path=prefix,before=before,after=after)]


def compare_runs(baseline, modified):
    """Raw numeric channel statistics; differences are not physical validation."""
    a,b=Path(baseline),Path(modified)
    ma,mb=verify_run(a),verify_run(b)
    if any(m['state']!='COMPLETED' for m in (ma,mb)):raise ValueError('Comparison requires completed runs')
    def read(p):
        with (p/'results.csv').open(encoding='utf-8',newline='') as stream:
            return [{k:float(v=='True') if v in ('True','False') else float(v) for k,v in row.items()} for row in csv.DictReader(stream)]
    ar,br=read(a),read(b)
    if [r['time_s'] for r in ar]!=[r['time_s'] for r in br]:raise ValueError('Comparison requires identical sample times')
    if set(ar[0])!=set(br[0]):raise ValueError('Comparison requires identical channels')
    metrics={}
    for k in ar[0]:
        x,y=np.array([r[k] for r in ar]),np.array([r[k] for r in br])
        metrics[k]=dict(baseline_rms=float(np.sqrt(np.mean(x*x))),modified_rms=float(np.sqrt(np.mean(y*y))),
                        maximum_absolute_difference=float(np.max(np.abs(y-x))))
        for label,values in (('baseline',x),('modified',y)):
            metrics[k].update({label+'_mae':float(np.mean(np.abs(values))),
                label+'_p95_absolute':float(np.percentile(np.abs(values),95)),label+'_maximum_absolute':float(np.max(np.abs(values)))})
            if ('saturated' in k or 'limit_active' in k) and set(values)<= {0.,1.}:
                metrics[k][label+'_active_sample_fraction']=float(values.mean())
    result=ComparisonResult(metrics=metrics,
        configuration_diff=configuration_diff(load_configuration(a/'configuration.json').scientific_payload(),
                                              load_configuration(b/'configuration.json').scientific_payload())).model_dump(mode='json')
    from marine_sat_sim.engineering.identity import compare_identities
    result['identity_comparison']=compare_identities(ma,mb)
    return result
