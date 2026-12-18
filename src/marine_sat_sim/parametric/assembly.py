"""Catalog migration, compatibility and compilation into the existing scenario."""
import copy
import numpy as np
from marine_sat_sim.components.models import Category
from marine_sat_sim.components.catalog import assembly_for, definition
from marine_sat_sim.components.binding import validate_definition, motor_parameters
from marine_sat_sim.components.compatibility import compatibility as slot_compatibility
from marine_sat_sim.application.service import build_scenario
from .models import (EngineeringComponent, ParameterEvidence, Check, CompatibilityReport,
                     SystemGraph, ModelNode, SolverSettings, SensorSettings,
                     SimulationConfiguration, SatelliteComposition, canonical, digest)

ROLE_CATEGORY = dict(az_motor=Category.MOTOR, el_motor=Category.MOTOR,
                     az_gearbox=Category.GEARBOX, el_gearbox=Category.GEARBOX,
                     encoder=Category.ENCODER, imu=Category.IMU,
                     current_sensor=Category.CURRENT_SENSOR, controller=Category.CONTROLLER)
MODEL_ADAPTERS = {Category.MOTOR:'existing coupled DC motor', Category.GEARBOX:'existing lossless coupled gears',
    Category.IMU:'existing complementary IMU', Category.ENCODER:'existing sampled absolute encoder',
    Category.CURRENT_SENSOR:'existing sampled current sensor', Category.CONTROLLER:'existing sampled voltage PID'}
PID_UNITS = dict(kp='V/rad', ki='V/(rad s)', kd='V s/rad', sample_time_s='s',
                 lower='V', upper='V', derivative_filter_s='s')


def migrate_component(component):
    if isinstance(component, EngineeringComponent):
        return EngineeringComponent.model_validate_json(component.model_dump_json())
    data = component.model_dump(mode='json')
    origins = {'SYNTHETIC':'SYNTHETIC','USER PROVIDED':'CONFIGURED',
               'MANUFACTURER SPECIFIED':'MANUFACTURER_DATASHEET','MEASURED':'MEASURED',
               'IDENTIFIED':'IMPORTED_DATASET','CALIBRATED':'IMPORTED_DATASET','VALIDATED':'IMPORTED_DATASET'}
    data['parameter_provenance'] = {p.key:dict(
        classification='VISUAL_ONLY' if p.effect=='VISUAL-ONLY' else origins[p.provenance.origin],
        source=p.provenance.source, uncertainty=p.provenance.uncertainty) for p in component.parameter_set.parameters}
    # Legacy revision remains part of identity; schema migration is never a
    # manufacturer-version or measured-data promotion.
    data['version'] = '1.0.0'
    return EngineeringComponent.model_validate(data)


def system_from_project(project, inputs):
    assets = project.asset_composition.assets if project.asset_composition else {}
    def node(model, parameters, asset=None, status='EXISTING_ADAPTER'):
        return ModelNode(model=model, parameters=parameters, asset=assets.get(asset), execution=status,
                         provenance=ParameterEvidence(classification='SYNTHETIC', source='Existing declared fixture / referenced provider'))
    return SystemGraph(
        environment=node('jonswap_steady_wind',dict(waves=inputs['waves'],wind=inputs['wind'])),
        vessel=node('prescribed_linear_six_dof',dict(reference_frame='NED/body',reaction='one_way')),
        hydrodynamics=node('analytic_exponential_oscillators',inputs['hydrodynamics'],'HydrodynamicModel'),
        antenna_mount=node('rigid_mount',dict(position_m=inputs['mount_position_m'],rotation=inputs['mount_rotation'])),
        antenna=node('moving_base_two_joint',dict(bodies=inputs['rigid_bodies'],axes=[a['load'] for a in inputs['axes']],
                                                wind=inputs['radome_drag'])),
        satellite=node('existing_tracking_provider',inputs['satellite'],'SatelliteDefinition'),
        orbit=node('existing_geo_sgp4',dict(mode=project.asset_composition.execution_mode if project.asset_composition else 'GEO'), 'OrbitModel'),
        rf=node('free_space_primitive',dict(pointing_loss='UNKNOWN',link_margin='NOT_IMPLEMENTED'),status='REFERENCE_ONLY'))


def from_project(project, epoch_utc='2026-09-27T12:00:00+00:00'):
    """Explicit migration; original project and its scientific hash are untouched."""
    project = project.model_copy(deep=True)
    scenario = build_scenario(project)
    inputs = scenario.configuration()
    assembly = assembly_for(project)
    by_type = {c.type:c.id for c in project.graph.components}
    components = {}
    for role in ROLE_CATEGORY:
        kind = 'gearbox' if role.endswith('gearbox') else 'pid' if role=='controller' else role
        original = assembly.definitions[assembly.instances[by_type[kind]].definition_id]
        components[role] = migrate_component(original)
    # Capture effective parameters, including already-applied experiment overrides.
    reverse = {'R':'resistance_ohm','L':'inductance_H','Kt':'kt_Nm_A','Ke':'ke_V_s_rad',
               'J_rotor':'inertia_kg_m2','B':'damping_Nm_s','voltage_limit':'voltage_limit_V'}
    for j, axis in enumerate(('az','el')):
        d = components[axis+'_motor']
        for p in d.parameter_set.parameters:
            if p.key in reverse: p.value = getattr(scenario.axes[j].motor.parameters, reverse[p.key])
            if p.key=='current_limit':p.value=scenario.axes[j].motor.limiter.parameters.current_limit_A
            if p.key=='speed_limit':p.value=scenario.axes[j].motor.limiter.parameters.speed_limit_rad_s
        components[axis+'_gearbox'].parameter_set.parameters[0].value = scenario.axes[j].gearbox.ratio
    for role,sensor in (('imu',scenario.imu),('encoder',scenario.encoders[0]),('current_sensor',scenario.current_sensors[0])):
        for p in components[role].parameter_set.parameters:
            if p.effect=='PHYSICS-ACTIVE':p.value=getattr(sensor.parameters,p.key)
    # Effective overrides are a new immutable configured identity, not an edit
    # to an existing catalog record with the same ID/version.
    for d in components.values():
        original=assembly.definitions[d.id]
        if canonical(d.parameter_set)!=canonical(original.parameter_set):
            d.id=d.id+'.configured-'+digest(d.parameter_set)[:12]
            d.parameter_set.id=d.id+'.parameters'
            for evidence in d.parameter_provenance.values():
                evidence.classification='CONFIGURED';evidence.source='Captured existing project/experiment effective input'
    pid = scenario.controllers[0].parameters.model_dump()
    if scenario.controllers[1].parameters.model_dump() != pid:
        raise ValueError('NEXT8 currently requires the shared PID configuration')
    components['controller'] = migrate_component(definition(Category.CONTROLLER,'pid-configured',
        'Sampled voltage PID', {k:(pid[k],u) for k,u in PID_UNITS.items()}))
    components['controller'].physics_model = MODEL_ADAPTERS[Category.CONTROLLER]
    if project.asset_composition and project.asset_composition.execution_mode=='SYNTHETIC_HYDRO_SGP4_REFERENCE':
        epoch_utc = project.asset_composition.simulation_start_utc
    refs = project.asset_composition.assets if project.asset_composition else {}
    return SimulationConfiguration(project=project,system=system_from_project(project,inputs), components=components,
        solver=SolverSettings(duration_s=project.duration_s),epoch_utc=epoch_utc,
        sensors=SensorSettings(imu_seed=scenario.imu.parameters.seed,
            encoder_seeds=tuple(s.parameters.seed for s in scenario.encoders),
            current_seeds=tuple(s.parameters.seed for s in scenario.current_sensors),
            gyro_bias=scenario.imu.parameters.gyro_bias,accelerometer_bias=scenario.imu.parameters.accelerometer_bias),
        initial_state=scenario.initial_state.tolist(),baseline_model_inputs=inputs,
        satellite_composition=SatelliteComposition(satellite=refs.get('SatelliteDefinition'),orbit=refs.get('OrbitModel')))


def component_checks(config, role, candidate):
    candidate = migrate_component(candidate)
    checks = []
    def add(rule, state, reason, **evidence):
        checks.append(Check(rule=role+'.'+rule,state=state,reason=reason,evidence=evidence))
    add('category','PASS' if candidate.category==ROLE_CATEGORY[role] else 'FAIL',
        'Declared category checked against executable role', actual=str(candidate.category),expected=str(ROLE_CATEGORY[role]))
    # Reuse established slot/interface logic for catalog components.
    assembly = assembly_for(config.project)
    kind = 'gearbox' if role.endswith('gearbox') else 'pid' if role=='controller' else role
    instance_id = next(c.id for c in config.project.graph.components if c.type==kind)
    old = slot_compatibility(candidate,assembly.slots[assembly.instances[instance_id].slot_id])
    mapping = {'COMPATIBLE':'PASS','CONDITIONALLY COMPATIBLE':'WARNING','INCOMPATIBLE':'FAIL','UNKNOWN':'UNKNOWN'}
    add('catalog_slot',mapping[old.state],'; '.join(old.reasons),checks=old.checks,source=candidate.provenance.model_dump())
    try:
        if role == 'controller':
            from marine_sat_sim.control.pid import PIDParameters
            values = candidate.parameter_set.values()
            if set(values) != set(PID_UNITS): raise ValueError('Unsupported PID parameter keys')
            PIDParameters(**values)
            if values['sample_time_s'] != config.solver.controller_sample_time_s: raise ValueError('NOT_IMPLEMENTED: independent controller scheduling')
        else:
            validate_definition(candidate)
        add('executable_parameters','PASS','Existing executable parameter validator accepted definition',model=candidate.physics_model)
    except ValueError as exc:
        add('executable_parameters','FAIL',str(exc))
    # Reject model labels that do not have a corresponding executable adapter.
    expected = MODEL_ADAPTERS[ROLE_CATEGORY[role]]
    add('model_adapter','PASS' if candidate.physics_model==expected else 'FAIL',
        'Only an explicit existing model adapter may execute',requested=candidate.physics_model,adapter=expected)
    for key,value in candidate.optional_physics.model_dump().items():
        if key=='schema_version': continue
        if value is None:
            continue  # Unknown optional coefficients remain inactive, never a PASS claim.
        supported = key=='gear_efficiency' and value==1
        add('optional.'+key,'PASS' if supported else 'FAIL',
            'Existing lossless transmission' if supported else 'NOT_IMPLEMENTED: '+key, value=value)
    return CompatibilityReport(checks=checks)


def compatibility(config):
    checks = [c for role,d in config.components.items() for c in component_checks(config,role,d).checks]
    for pair in (('az_motor','az_gearbox'),('el_motor','el_gearbox')):
        checks.append(Check(rule='coupling.'+'.'.join(pair),state='PASS',
            reason='Existing geared rotor adapter: N multiplies rotor coordinate and torque; efficiency=1',
            evidence=dict(ratio=config.components[pair[1]].parameter_set.values().get('ratio'),source='SYNTHETIC adapter, not OEM fit')))
    checks.append(Check(rule='sensor_controller',state='PASS',reason='Existing synchronous 100 Hz SI measurements',
                        evidence=dict(sample_time_s=config.solver.controller_sample_time_s)))
    checks.append(Check(rule='antenna_mount',state='WARNING',reason='Rigid fixture mount only; mechanical/OEM fit not validated',
                        evidence=config.system.antenna_mount.provenance.model_dump()))
    expected = system_from_project(config.project,config.baseline_model_inputs)
    checks.append(Check(rule='system_adapter',state='PASS' if config.system==expected else 'FAIL',
        reason='Supported graph must match captured inputs; change environment through project then remigrate. Unsupported model edits cannot execute.'))
    try:
        config.project.validate_project(executable=True)
        checks.append(Check(rule='satellite_orbit',state='PASS',reason='Existing registered provider validation accepted configuration'))
    except ValueError as exc:
        checks.append(Check(rule='satellite_orbit',state='FAIL',reason=str(exc)))
    return CompatibilityReport(checks=checks)


def hot_swap(config, role, candidate):
    if role not in config.components: raise ValueError('Unknown component role')
    config = SimulationConfiguration.model_validate_json(config.model_dump_json())
    candidate = migrate_component(candidate)
    report = component_checks(config,role,candidate)
    if report.state in ('FAIL','UNKNOWN'):
        raise ValueError(report.state+': '+'; '.join(c.reason for c in report.checks if c.state in ('FAIL','UNKNOWN')))
    previous = config.components[role]
    if (previous.id,previous.version)==(candidate.id,candidate.version) and canonical(previous.parameter_set)!=canonical(candidate.parameter_set):
        raise ValueError('Scientific parameter revision requires a new component ID or version')
    if role.endswith('gearbox'):
        index = 14 if role=='az_gearbox' else 17
        ratio = candidate.parameter_set.values()['ratio']/previous.parameter_set.values()['ratio']
        config.initial_state[index] *= ratio
        config.initial_state[index-1] *= ratio
    config.components[role] = candidate
    config.history.append(dict(role=role,before=previous.model_dump(mode='json'),after=candidate.model_dump(mode='json'),
                               compatibility=report.model_dump(mode='json'),status=report.state))
    return SimulationConfiguration.model_validate_json(config.model_dump_json())


def compile_configuration(config):
    """The existing Cummins/MovingBase/PID models remain the only solver path."""
    config = SimulationConfiguration.model_validate_json(config.model_dump_json())
    report = compatibility(config)
    if report.state in ('FAIL','UNKNOWN'):
        raise ValueError('Configuration compatibility '+report.state+': '+canonical(report))
    scenario = build_scenario(config.project)
    if canonical(scenario.configuration()) != canonical(config.baseline_model_inputs):
        raise ValueError('Historical defaults/dataset drift: remigration or pinned source required')
    from marine_sat_sim.motors.limits import CurrentSpeedLimiter, LimitParameters
    from marine_sat_sim.antenna.gearbox import IdealGearbox
    from marine_sat_sim.antenna.moving_base import MovingBaseMechanism, RigidBodyParameters
    from marine_sat_sim.antenna.coupled_plant import CoupledAntennaPlant
    from marine_sat_sim.sensors.imu import IMU, IMUParameters
    from marine_sat_sim.sensors.encoder import Encoder, EncoderParameters
    from marine_sat_sim.sensors.current_sensor import CurrentSensor, CurrentSensorParameters
    from marine_sat_sim.control.pid import PID, PIDParameters
    bodies = [b.model_dump() for b in scenario.mechanism.bodies]
    for j,axis in enumerate(('az','el')):
        values = config.components[axis+'_motor'].parameter_set.values()
        motor = scenario.axes[j].motor
        motor.parameters = motor_parameters(values)
        limits = motor.limiter.parameters.model_dump()
        limits.update(current_limit_A=values['current_limit'],speed_limit_rad_s=values['speed_limit'])
        motor.limiter = CurrentSpeedLimiter(LimitParameters(**limits),motor.parameters)
        ratio = config.components[axis+'_gearbox'].parameter_set.values()['ratio']
        scenario.axes[j].gearbox = IdealGearbox(ratio=ratio)
        inertia=values['J_rotor'];principal=[inertia/2]*3;principal[2 if j==0 else 1]=inertia
        bodies[4+j]['inertia_com_kg_m2']=np.diag(principal).tolist()
        bodies[4+j]['coordinate_multiplier']=ratio
    scenario.mechanism=MovingBaseMechanism(tuple(RigidBodyParameters(**b) for b in bodies))
    scenario.plant=CoupledAntennaPlant(scenario.mechanism,tuple(a.motor for a in scenario.axes),
                                     tuple(a.gearbox for a in scenario.axes),tuple(a.parameters for a in scenario.axes))
    # Catalog effect classification controls propagation; metadata never enters models.
    def values(role):
        return {p.key:p.value for p in config.components[role].parameter_set.parameters if p.effect=='PHYSICS-ACTIVE'}
    params=scenario.imu.parameters.model_dump();params.update(values('imu'),seed=config.sensors.imu_seed,
                gyro_bias=config.sensors.gyro_bias,accelerometer_bias=config.sensors.accelerometer_bias)
    scenario.imu=IMU(IMUParameters(**params))
    if hasattr(scenario,'installed_imu'): scenario.installed_imu.sensor=scenario.imu
    for j in range(2):
        params=scenario.encoders[j].parameters.model_dump();params.update(values('encoder'),seed=config.sensors.encoder_seeds[j])
        scenario.encoders[j]=Encoder(EncoderParameters(**params))
        params=scenario.current_sensors[j].parameters.model_dump();params.update(values('current_sensor'),seed=config.sensors.current_seeds[j])
        scenario.current_sensors[j]=CurrentSensor(CurrentSensorParameters(**params))
    for j in range(2):
        params=scenario.controllers[j].parameters.model_dump();params.update(values('controller'))
        scenario.controllers[j]=PID(PIDParameters(**params))
    # Hydro ICs are prescribed by the existing trajectory; arbitrary alternatives
    # would need a new integration contract and must not be silently overwritten.
    if config.initial_state[:12]!=scenario.initial_state[:12].tolist():
        raise ValueError('NOT_IMPLEMENTED: different prescribed hydro initial conditions')
    scenario.initial_state=np.array(config.initial_state,dtype=float)
    for j,a in enumerate(scenario.axes):
        angle=scenario.initial_state[14+3*j]/a.gearbox.ratio
        if not a.parameters.minimum_rad<=angle<=a.parameters.maximum_rad:raise ValueError('Initial joint angle outside mechanical limits')
    return scenario


def register_components(registry, config):
    """Register exact descriptors with the EXISTING AssetRegistry."""
    from marine_sat_sim.assets.models import AssetDefinition, DatasetProvenance
    for d in config.components.values():
        scientific=d.model_dump(mode='json');scientific.pop('visual');scientific.pop('visual_asset_id')
        registry.register(AssetDefinition(asset_id=d.id,version=d.version,kind='ComponentDefinition',name=d.name,
            provenance=DatasetProvenance(classification='USER_PROVIDED',source='NEXT8 serialized component; see per-parameter provenance',license='UNKNOWN'),
            capabilities=dict(definition_sha256=digest(scientific),model=d.physics_model)))
    return registry
