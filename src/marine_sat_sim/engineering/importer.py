"""Import a legacy Project or SimulationConfiguration. No silent defaults."""
from marine_sat_sim.application.project import Project
from marine_sat_sim.engineering.errors import ConfigurationError, fail
from marine_sat_sim.engineering.models import EngineeringConfiguration, Presentation, RoleParameter, RoleRecord

EXECUTABLE_ROLES = (
    'environment', 'hydrodynamic_model', 'vessel_model', 'antenna_plant',
    'az_motor', 'el_motor', 'az_gearbox', 'el_gearbox', 'encoder', 'imu',
    'current_sensor', 'controller', 'satellite', 'orbit', 'rf',
)

# Keys the existing binders know how to execute. Anything else physics-active is a hard failure.
KNOWN_ACTIVE = {
    'MOTOR': {'R', 'L', 'Kt', 'Ke', 'J_rotor', 'B', 'voltage_limit', 'current_limit', 'speed_limit'},
    'GEARBOX': {'ratio'},
    'ENCODER': {'counts_per_revolution', 'noise_std_rad'},
    'IMU': {'gyro_noise_std', 'accelerometer_noise_std', 'tilt_filter_time_s'},
    'CURRENT SENSOR': {'noise_std_A', 'bias_A', 'range_A'},
    'CONTROLLER': {'kp', 'ki', 'kd', 'sample_time_s', 'lower', 'upper', 'derivative_filter_s',
                   'Kp', 'Ki', 'Kd', 'sample_time', 'voltage_limit'},
}

SOLVER_METHOD = 'Cummins-Newmark / RK4'


def _presentation(display: dict) -> Presentation:
    """Copy stored ids. Do not call visual resolvers; they substitute V1."""
    if not isinstance(display, dict):
        raise ConfigurationError([fail('presentation', 'display', 'Display block is not an object',
                                       'Reload the project. No visual default was applied.')])
    radome = display.get('unreal_antenna_radome_visible', True)
    if not isinstance(radome, bool):
        raise ConfigurationError([fail('presentation', 'radome_visible', 'Radome flag is not a boolean',
                                       'Set radome visibility true or false.')])
    overlays = display.get('overlays', True)
    if not isinstance(overlays, bool):
        raise ConfigurationError([fail('presentation', 'overlays', 'Overlay flag is not a boolean',
                                       'Set overlays true or false.')])
    camera = display.get('camera') or 'FOLLOW'
    return Presentation(
        visual_vessel_id=display.get('unreal_visual_vessel_asset_id'),
        visual_antenna_id=display.get('unreal_visual_antenna_asset_id'),
        camera_mode=str(camera),
        overlays=overlays,
        radome_visible=radome,
    )


def _reject_unknown_active(project: Project) -> None:
    if project.engineering is None:
        return
    findings = []
    for definition in project.engineering.definitions.values():
        category = str(definition.category)
        known = KNOWN_ACTIVE.get(category)
        if known is None:
            continue
        for parameter in definition.parameter_set.parameters:
            if parameter.effect == 'PHYSICS-ACTIVE' and parameter.key not in known:
                findings.append(fail(
                    definition.id, parameter.key,
                    f'Physics-active parameter {parameter.key} has no executable binding',
                    'Remove it or map it to an existing model parameter. It was not discarded.'))
            origin = parameter.provenance.origin if parameter.effect == 'PHYSICS-ACTIVE' else None
            if origin == 'UNKNOWN':
                findings.append(fail(definition.id, parameter.key,
                                     'UNKNOWN provenance cannot supply a physics-active value',
                                     'Set a real provenance or remove the parameter from the physics set.'))
    if findings:
        raise ConfigurationError(findings)


def _installed_definition(project: Project, instance_id: str):
    """Catalog definition stored by Replace. None until the first installation."""
    engineering = project.engineering
    if engineering is None:
        return None
    instance = engineering.instances.get(instance_id)
    if instance is None:
        raise ConfigurationError([fail(instance_id, 'instance', 'Installed component is missing',
                                       'Restore the assembly. A default was not inserted.')])
    definition = engineering.definitions.get(instance.definition_id)
    if definition is None:
        raise ConfigurationError([fail(instance_id, 'definition', 'Installed definition is missing',
                                       'Restore the catalog definition. It was not invented.')])
    return definition


def _role_from_definition(definition) -> RoleRecord:
    """Physics-active catalog fields only. Visual and metadata stay out of the role."""
    active = [parameter for parameter in definition.parameter_set.parameters if parameter.effect == 'PHYSICS-ACTIVE']
    if not active:
        raise ConfigurationError([fail(definition.id, 'parameters',
                                       'Installed component has no executable parameters',
                                       'Choose a component with an implemented physics binding.')])
    if definition.physics_model in ('NOT_IMPLEMENTED', 'NOT_MODELED', 'UNKNOWN', ''):
        raise ConfigurationError([fail(definition.id, 'physics_model',
                                       'Installed component has no executable model',
                                       'Choose a reviewed adapter. Reference data was not installed.')])
    parameters = {}
    for parameter in active:
        origin = parameter.provenance.origin
        if origin in ('UNKNOWN', 'VISUAL_ONLY'):
            raise ConfigurationError([fail(definition.id, parameter.key,
                                           f'{origin} provenance cannot supply a physics-active value',
                                           'Choose an executable parameter.')])
        parameters[parameter.key] = RoleParameter(
            value=parameter.value, unit=parameter.unit, effect='PHYSICS-ACTIVE', provenance=origin)
    return RoleRecord(
        component_id=definition.id,
        version=definition.parameter_set.revision,
        classification='PHYSICS_ONLY',
        physics_implementation=definition.physics_model,
        parameters=parameters,
    )


def _executable_role(project: Project, instance_id: str, graph_component, implementation: str) -> RoleRecord:
    definition = _installed_definition(project, instance_id)
    if definition is None:
        return RoleRecord(
            component_id=graph_component.id, classification='PHYSICS_ONLY',
            physics_implementation=implementation, parameters=_graph_parameters(graph_component))
    from marine_sat_sim.components.models import Category
    expected = {
        'az_motor': Category.MOTOR, 'el_motor': Category.MOTOR,
        'gearbox': Category.GEARBOX, 'encoder': Category.ENCODER,
    }.get(instance_id)
    if expected is not None and definition.category != expected:
        raise ConfigurationError([fail(instance_id, 'category',
                                       f'Installed category {definition.category} cannot fill this role',
                                       'Install a compatible catalog component.')])
    return _role_from_definition(definition)


def _graph_parameters(component) -> dict[str, RoleParameter]:
    from marine_sat_sim.application.project import REGISTRY
    specs = {parameter.name: parameter for parameter in REGISTRY[component.type].parameters}
    return {key: RoleParameter(value=value, unit=specs[key].unit, effect='PHYSICS-ACTIVE', provenance='SYNTHETIC')
            for key, value in component.parameters.items()}


def _roles_from_project(project: Project) -> dict[str, RoleRecord]:
    by_type = {component.type: component for component in project.graph.components}
    missing = [role for role in ('ocean', 'hydro', 'vessel', 'antenna', 'az_motor', 'el_motor', 'gearbox',
                                 'encoder', 'imu', 'current_sensor', 'pid', 'satellite') if role not in by_type]
    if missing:
        raise ConfigurationError([fail('graph', role, 'Required component is missing',
                                       'Restore the component. A default was not inserted.') for role in missing])
    hydro = by_type['hydro'].parameters.get('dataset')
    if hydro != 'synthetic_exponential_oscillators':
        raise ConfigurationError([fail(
            'hydrodynamic_model', 'dataset',
            f'Dataset {hydro!r} is not an executable time-domain model',
            'Use the synthetic oscillator fixture. S175 stays frequency-domain reference only.')])
    roles = {
        'environment': RoleRecord(component_id='environment.jonswap_wind', classification='PHYSICS_ONLY',
                                  physics_implementation='jonswap_steady_wind',
                                  parameters=_graph_parameters(by_type['ocean']) | _graph_parameters(by_type['wind'])
                                  if 'wind' in by_type else _graph_parameters(by_type['ocean'])),
        'hydrodynamic_model': RoleRecord(component_id='hydro.analytic_exponential_oscillators',
                                         classification='PHYSICS_ONLY',
                                         physics_implementation='analytic_exponential_oscillators',
                                         parameters=_graph_parameters(by_type['hydro'])),
        'vessel_model': RoleRecord(component_id='vessel.prescribed_linear_six_dof', classification='PHYSICS_ONLY',
                                   physics_implementation='prescribed_linear_six_dof',
                                   parameters=_graph_parameters(by_type['vessel'])),
        'antenna_plant': RoleRecord(component_id='antenna.moving_base_two_joint', classification='PHYSICS_AND_VISUAL',
                                    physics_implementation='moving_base_two_joint',
                                    parameters=_graph_parameters(by_type['antenna'])),
        'encoder': _executable_role(project, 'encoder', by_type['encoder'],
                                    'existing sampled absolute encoder'),
        'imu': RoleRecord(component_id=by_type['imu'].id, classification='PHYSICS_ONLY',
                          physics_implementation='existing complementary IMU',
                          parameters=_graph_parameters(by_type['imu'])),
        'current_sensor': RoleRecord(component_id=by_type['current_sensor'].id, classification='PHYSICS_ONLY',
                                     physics_implementation='existing sampled current sensor',
                                     parameters=_graph_parameters(by_type['current_sensor'])),
        'controller': RoleRecord(component_id=by_type['pid'].id, classification='PHYSICS_ONLY',
                                 physics_implementation='existing sampled voltage PID',
                                 parameters=_graph_parameters(by_type['pid'])),
        'satellite': RoleRecord(component_id=by_type['satellite'].id, classification='PHYSICS_AND_VISUAL',
                                physics_implementation='existing_tracking_provider',
                                parameters=_graph_parameters(by_type['satellite'])),
        'orbit': RoleRecord(component_id='orbit.existing_geo_sgp4', classification='PHYSICS_ONLY',
                            physics_implementation='existing_geo_sgp4', parameters={}),
        'rf': RoleRecord(component_id='rf.not_modeled', classification='REFERENCE_ONLY',
                         physics_implementation='NOT_MODELED', parameters={}),
    }
    for axis, graph_type in (('az', 'az_motor'), ('el', 'el_motor')):
        motor = by_type[graph_type]
        roles[axis + '_motor'] = _executable_role(
            project, graph_type, motor, 'existing coupled DC motor')
        gear = by_type['gearbox']
        roles[axis + '_gearbox'] = _executable_role(
            project, 'gearbox', gear, 'existing lossless coupled gears')
    if 'wind' not in by_type:
        raise ConfigurationError([fail('environment', 'wind', 'Wind component is missing',
                                       'Restore the wind component. A default wind was not inserted.')])
    return roles


def import_project(project: Project) -> EngineeringConfiguration:
    """Copy one project into EngineeringConfiguration. Unmapped physics-active data fails."""
    _reject_unknown_active(project)
    try:
        project = Project.model_validate_json(project.model_dump_json()).validate_project(executable=True)
    except (ValueError, TypeError) as exc:
        raise ConfigurationError([fail('project', 'schema', str(exc),
                                       'Correct the reported field. The run was not started.')]) from exc
    payload = project.model_dump(mode='json')
    display = payload.pop('display', {}) or {}
    presentation = _presentation(display)
    ocean = next(component.parameters for component in project.graph.components if component.type == 'ocean')
    seeds = {
        'ocean': ocean['seed'],
        'sensor_fixture': 'SCENARIO_DEFAULT_UNLESS_ENGINEERING_BINDING',
        'note': 'Sensor noise seeds stay in the scenario fixture unless a SimulationConfiguration binding overrides them.',
    }
    hydro_dt = next(component.parameters['dt_s'] for component in project.graph.components if component.type == 'seakeeping')
    return EngineeringConfiguration(
        name=project.name,
        binding='PROJECT_NATIVE',
        solver={'method': SOLVER_METHOD, 'dt_s': project.dt_s, 'hydro_dt_s': hydro_dt, 'duration_s': project.duration_s},
        seeds=seeds,
        roles=_roles_from_project(project),
        project_payload=payload,
        presentation=presentation,
        warnings=['GEOMETRY MATCH: NOT MATCHED. The visual vessel is not a hydrodynamic identity.'],
    )


def import_simulation_configuration(config) -> EngineeringConfiguration:
    """Capture a NEXT-8 configuration without dropping parameters."""
    from marine_sat_sim.parametric.models import SimulationConfiguration
    try:
        config = SimulationConfiguration.model_validate_json(config.model_dump_json())
    except (ValueError, TypeError) as exc:
        raise ConfigurationError([fail('SimulationConfiguration', 'schema', str(exc),
                                       'The captured configuration was not modified to force a run.')]) from exc
    base = import_project(config.project)
    roles = dict(base.roles)
    for role, component in config.components.items():
        active = {}
        for parameter in component.parameter_set.parameters:
            if parameter.effect != 'PHYSICS-ACTIVE':
                continue
            origin = component.parameter_provenance[parameter.key].classification
            if origin in ('UNKNOWN', 'VISUAL_ONLY'):
                raise ConfigurationError([fail(role, parameter.key,
                                               f'{origin} provenance cannot supply a physics-active value',
                                               'Change provenance or remove the parameter from the executable set.')])
            active[parameter.key] = RoleParameter(value=parameter.value, unit=parameter.unit,
                                                  effect='PHYSICS-ACTIVE', provenance=origin)
        roles[role] = RoleRecord(
            component_id=component.id, version=component.version, classification='PHYSICS_ONLY',
            physics_implementation=component.physics_model, parameters=active)
    roles['rf'] = RoleRecord(component_id='rf.free_space_primitive', classification='REFERENCE_ONLY',
                             physics_implementation='NOT_MODELED', parameters={})
    return base.model_copy(update={
        'binding': 'SIMULATION_CONFIGURATION',
        'name': config.name,
        'roles': roles,
        'simulation_configuration': config.model_dump(mode='json'),
        'solver': {'method': SOLVER_METHOD, 'dt_s': config.solver.dt_s, 'hydro_dt_s': config.solver.hydro_dt_s,
                   'duration_s': config.solver.duration_s},
        'seeds': {'ocean': base.seeds['ocean'], 'imu': config.sensors.imu_seed,
                  'encoder': list(config.sensors.encoder_seeds), 'current': list(config.sensors.current_seeds)},
    })


def set_ocean_seed(config: EngineeringConfiguration, seed: int) -> EngineeringConfiguration:
    if config.binding != 'PROJECT_NATIVE':
        raise ConfigurationError([fail('seeds', 'ocean', 'Edit the captured SimulationConfiguration ocean seed',
                                       'Change the project, then import again.')])
    payload = config.model_dump(mode='json')
    found = False
    for component in payload['project_payload']['graph']['components']:
        if component['type'] == 'ocean':
            component['parameters']['seed'] = seed
            found = True
    if not found:
        raise ConfigurationError([fail('environment', 'seed', 'Ocean component is missing', 'Restore the ocean component.')])
    payload['roles']['environment']['parameters']['seed'] = {
        'value': seed, 'unit': '1', 'effect': 'PHYSICS-ACTIVE', 'provenance': 'CONFIGURED'}
    payload['seeds']['ocean'] = seed
    payload['revision'] = config.revision + 1
    return EngineeringConfiguration.model_validate(payload)


def set_role_override(config: EngineeringConfiguration, role: str, values: dict) -> EngineeringConfiguration:
    """Physics edit. Switches execution to role overrides on top of the project scenario."""
    if role not in config.roles:
        raise ConfigurationError([fail(role, 'role', 'Unknown role', 'Choose an executable role.')])
    if config.roles[role].classification == 'REFERENCE_ONLY':
        raise ConfigurationError([fail(role, 'classification', 'REFERENCE_ONLY cannot be installed as physics',
                                       'Choose an executable component.')])
    if config.roles[role].physics_implementation in ('NOT_IMPLEMENTED', 'NOT_MODELED', 'UNKNOWN'):
        raise ConfigurationError([fail(role, 'physics_implementation', 'This role has no executable model',
                                       'Do not run it. Supply an implemented model first.')])
    overrides = dict(config.role_overrides or {})
    overrides[role] = dict(values)
    return config.model_copy(update={'role_overrides': overrides, 'revision': config.revision + 1})


def load_engineering_configuration(data: dict) -> EngineeringConfiguration:
    """Reject non-finite documents as configuration failures, not tracebacks for the operator."""
    try:
        return EngineeringConfiguration.model_validate(data)
    except Exception as exc:
        text = str(exc)
        status_reason = 'Non-finite or invalid configuration document' if 'nan' in text.lower() or 'finite' in text.lower() else text
        raise ConfigurationError([fail('configuration', 'document', status_reason,
                                       'Correct the reported field. The solver was not started.')]) from exc


def with_presentation(config: EngineeringConfiguration, **fields) -> EngineeringConfiguration:
    presentation = config.presentation.model_copy(update=fields)
    return config.model_copy(update={'presentation': presentation})
