"""Additive, versioned input identities. Never compile, integrate or rewrite evidence.

Legacy hash algorithms remain untouched. This contract names the existing binders
and their declared numerical dependencies, not a proof of physical equivalence.
See docs/ENGINEERING_CONFIGURATION.md for the field/consumer and migration rules.
"""
from copy import deepcopy
from marine_sat_sim.parametric.models import canonical, digest

SCHEMA = 'marinesat.identity'
VERSION = 2
PHYSICS_SCHEMA = 'marinesat.physics-inputs.v1'
EXECUTION_CONTRACT = 'existing-cummins-moving-base-adapters-2026-10-06'
WAVE_KEYS = ('hs_m', 'tp_s', 'gamma', 'bins', 'seed', 'direction_rad', 'omega_min', 'omega_max')
NATIVE_ROLES = ('az_motor', 'el_motor', 'gearbox', 'imu', 'encoder', 'current_sensor')


def _component_parameters(definition):
    # Validated bindings require these exact active keys. Never infer installation
    # physics from effect labels: the IMU exception is determined by its consumer.
    return {p.key: {'value': p.value, 'unit': p.unit}
            for p in definition.parameter_set.parameters if p.effect == 'PHYSICS-ACTIVE'}


def project_physics_payload(project):
    """Read the input owners used by build_scenario/apply_components; no defaults run."""
    values = {c.type: c.parameters for c in project.graph.components}
    waves = {key: values['ocean'][key] for key in WAVE_KEYS}
    wind = {key: values['wind'][key] for key in ('speed', 'direction')}
    overrides = dict(project.experiment_overrides)
    if 'scenario.heading_rad' in overrides:
        waves['direction_rad'] = overrides.pop('scenario.heading_rad')
    if 'scenario.wind_heading_rad' in overrides:
        wind['direction'] = overrides.pop('scenario.wind_heading_rad')
    installed = None
    if project.engineering is not None:
        assembly = project.engineering
        by_type = {c.type: c.id for c in project.graph.components}
        installed = {}
        for role in NATIVE_ROLES:
            instance = assembly.instances[by_type[role]]
            installed[role] = _component_parameters(assembly.definitions[instance.definition_id])
        imu = assembly.instances[by_type['imu']].installation
        installed['imu_installation'] = dict(parent_frame=imu.parent_frame,
            position_m=imu.position_m, orientation_rpy_rad=imu.orientation_rpy_rad)
    composition = None
    if project.asset_composition is not None:
        composition = project.asset_composition.model_dump(mode='json')
        # This map asserts catalog identity, not a second component binder.
        composition.pop('component_bindings', None)
    return dict(contract=EXECUTION_CONTRACT, scenario=project.scenario,
        dt_s=project.dt_s, duration_s=project.duration_s, waves=waves, wind=wind,
        satellite_longitude_deg=values['satellite']['longitude_deg'],
        asset_composition=composition, installed=installed, overrides=overrides)


def project_presentation_payload(project):
    result = dict(display=project.display, plot_layout=project.plot_layout,
        graph={c.id: dict(position=c.position, label=c.label) for c in project.graph.components})
    if project.engineering is not None:
        assembly = project.engineering
        imu_ids = {c.id for c in project.graph.components if c.type == 'imu'}
        result['installations'] = {key: instance.installation.model_dump(mode='json')
            for key, instance in assembly.instances.items() if key not in imu_ids}
        result['visuals'] = {key: assembly.definitions[i.definition_id].visual.model_dump(mode='json')
            if hasattr(assembly.definitions[i.definition_id].visual, 'model_dump')
            else assembly.definitions[i.definition_id].visual
            for key, i in assembly.instances.items()}
    return result


def simulation_physics_payload(config):
    # Retain captured numerical defaults as a conservative execution dependency:
    # compile_configuration rejects their drift even when an override masks a value.
    # Output choices, system presentation/provenance and component names are absent.
    return dict(contract=EXECUTION_CONTRACT, binding='SIMULATION_CONFIGURATION',
        project=project_physics_payload(config.project),
        baseline_model_inputs=deepcopy(config.baseline_model_inputs),
        components={role: _component_parameters(d) for role, d in config.components.items()},
        solver=config.solver.model_dump(mode='json'), sensors=config.sensors.model_dump(mode='json'),
        initial_state=list(config.initial_state))


def engineering_physics_payload(config):
    if config.binding == 'SIMULATION_CONFIGURATION':
        from marine_sat_sim.parametric.models import SimulationConfiguration
        return simulation_physics_payload(SimulationConfiguration.model_validate(config.simulation_configuration))
    return dict(binding='PROJECT_NATIVE', project=project_physics_payload(config.restored_project()),
                role_overrides=deepcopy(config.role_overrides))


def physics_digest(payload):
    return digest(dict(schema=PHYSICS_SCHEMA, inputs=payload))


def _envelope(physics, output_channels, presentation, legacy, semantics=None):
    physics_id = physics_digest(physics)
    output = dict(schema='marinesat.observation.v1', policy='FULL_RAW',
                  telemetry_contract='existing-raw-SI-with-derived-telemetry',
                  requested_channels=list(output_channels), selection_effect='DISPLAY_SUBSET_NOT_ROW_FILTER')
    return dict(schema=SCHEMA, version=VERSION, physics_schema=PHYSICS_SCHEMA,
        physics_identity=physics_id,
        experiment_identity=digest(dict(schema='marinesat.experiment-semantics.v1',
            physics_identity=physics_id, semantics=semantics or {'execution': 'single-run'})),
        output_identity=digest(output), output=output,
        presentation_identity=digest(dict(schema='marinesat.presentation.v1', settings=presentation)),
        legacy=legacy)


def simulation_identities(config):
    presentation = project_presentation_payload(config.project)
    presentation['component_visuals'] = {role: dict(visual=d.visual.model_dump(mode='json'),
        visual_asset_id=d.visual_asset_id) for role, d in config.components.items()}
    presentation['satellite_composition'] = config.satellite_composition.model_dump(mode='json')
    return _envelope(simulation_physics_payload(config), config.output_channels, presentation,
        dict(schema='simulation-configuration-legacy-v1', scientific_fingerprint=config.scientific_fingerprint))


def engineering_identities(config):
    presentation = project_presentation_payload(config.restored_project())
    presentation['presentation'] = config.presentation.model_dump(mode='json')
    presentation['geometry_match_status'] = config.geometry_match_status
    channels = []
    if config.binding == 'SIMULATION_CONFIGURATION':
        from marine_sat_sim.parametric.models import SimulationConfiguration
        captured = SimulationConfiguration.model_validate(config.simulation_configuration)
        channels = captured.output_channels
        presentation['captured_presentation_identity'] = simulation_identities(captured)['presentation_identity']
    return _envelope(engineering_physics_payload(config), channels, presentation,
        dict(schema='engineering-configuration-legacy-v1', scientific_fingerprint=config.scientific_fingerprint))


def project_identities(project, experiment=None):
    from marine_sat_sim.experiments.models import digest as legacy_digest, scientific_project
    physics = dict(binding='PROJECT_NATIVE', project=project_physics_payload(project), role_overrides=None)
    semantics = None
    if experiment is not None:
        semantics = dict(execution='experiment-run', solver=experiment.solver,
            seed_policy=experiment.seed_policy.model_dump(mode='json'),
            metrics=[m.model_dump(mode='json') for m in experiment.metrics],
            analysis_window=experiment.analysis_window.model_dump(mode='json'))
    return _envelope(physics, [] if experiment is None else experiment.output_channels,
        project_presentation_payload(project),
        dict(schema='experiment-project-legacy-v1', input_hash=legacy_digest(scientific_project(project))), semantics)


def compare_identities(left, right):
    """Missing/unknown versions are NOT COMPARABLE, never inferred from legacy hashes."""
    a, b = left.get('identities'), right.get('identities')
    valid = all(isinstance(m, dict) and m.get('schema') == SCHEMA and m.get('version') == VERSION
                and m.get('physics_schema') == PHYSICS_SCHEMA
                and all(isinstance(m.get(scope + '_identity'), str)
                        and len(m[scope + '_identity']) == 64
                        and all(c in '0123456789abcdef' for c in m[scope + '_identity'])
                        for scope in ('physics', 'experiment', 'output', 'presentation'))
                for m in (a, b))
    result = {'status': 'COMPARABLE' if valid else 'UNAVAILABLE_OR_UNSUPPORTED'}
    for scope in ('physics', 'experiment', 'output', 'presentation'):
        key = scope + '_identity'
        result[scope + '_equal'] = (a[key] == b[key]) if valid and a.get(key) and b.get(key) else None
    return result


def verify_identities(stored, expected):
    """Verify a present envelope; callers skip absent keys for historical records."""
    if canonical(stored) != canonical(expected):
        raise ValueError('Versioned identity metadata mismatch or unsupported identity version')
