"""Fail closed. UNKNOWN is a failure, never a pass."""
import math
from marine_sat_sim.engineering.errors import Finding, ConfigurationError, fail
from marine_sat_sim.engineering.importer import EXECUTABLE_ROLES
from marine_sat_sim.engineering.models import EngineeringConfiguration

UNITS = {
    'R': {'ohm'}, 'L': {'H'}, 'Kt': {'N m/A'}, 'Ke': {'V s/rad'}, 'J_rotor': {'kg m²'},
    'B': {'N m s/rad'}, 'voltage_limit': {'V'}, 'current_limit': {'A'}, 'speed_limit': {'rad/s'},
    'ratio': {'1'}, 'kp': {'V/rad'}, 'ki': {'V/(rad s)'}, 'kd': {'V s/rad'},
    'Kp': {'V/rad'}, 'Ki': {'V/(rad s)'}, 'Kd': {'V s/rad'},
    'seed': {'1'}, 'hs_m': {'m'},
}


def _finite(value) -> bool:
    if isinstance(value, bool) or isinstance(value, str):
        return isinstance(value, str)
    return isinstance(value, (int, float)) and math.isfinite(value)


def validate_configuration(config: EngineeringConfiguration) -> list[Finding]:
    findings: list[Finding] = []
    if config.configuration_type != 'ENGINEERING_CONFIGURATION':
        findings.append(fail('configuration', 'type', 'Not an EngineeringConfiguration', 'Import the project again.'))
    if config.geometry_match_status not in ('NOT_MATCHED', 'MATCH_DECLARED'):
        findings.append(fail('identity', 'geometry_match_status', 'Unknown geometry match status', 'Use NOT_MATCHED unless a hydro package is explicitly declared.'))
    missing = [role for role in EXECUTABLE_ROLES if role not in config.roles]
    for role in missing:
        findings.append(fail(role, 'role', 'Required role is unresolved', 'Map the role. No default component was selected.'))
    for role, record in config.roles.items():
        if role in ('az_motor', 'el_motor', 'az_gearbox', 'el_gearbox', 'encoder', 'imu', 'current_sensor', 'controller'):
            if record.classification == 'REFERENCE_ONLY':
                findings.append(fail(role, 'classification', 'REFERENCE_ONLY is installed in a physics role',
                                     'Install an executable component or leave the reference record out of the plant.'))
            if record.classification == 'VISUAL_ONLY':
                findings.append(fail(role, 'classification', 'VISUAL_ONLY cannot drive this physics role',
                                     'Choose a physics implementation.'))
            if record.physics_implementation in ('NOT_IMPLEMENTED', 'UNKNOWN', ''):
                findings.append(fail(role, 'physics_implementation',
                                     f'Physics implementation is {record.physics_implementation or "empty"}',
                                     'UNKNOWN and NOT_IMPLEMENTED do not run.'))
        if record.physics_implementation == 'UNKNOWN':
            findings.append(fail(role, 'physics_implementation', 'UNKNOWN physics compatibility is a failure',
                                 'Replace the component with a known adapter.'))
        for key, parameter in record.parameters.items():
            if parameter.effect == 'PHYSICS-ACTIVE' and parameter.provenance in ('UNKNOWN', 'VISUAL_ONLY'):
                findings.append(fail(role, key, f'{parameter.provenance} provenance on a physics-active value',
                                     'Declare a real provenance or remove the value from the physics set.'))
            if parameter.effect == 'PHYSICS-ACTIVE' and not _finite(parameter.value):
                findings.append(fail(role, key, 'Physics-active value is not a finite number or text',
                                     'Replace NaN or infinity.'))
            allowed = UNITS.get(key)
            if allowed and parameter.unit not in allowed:
                findings.append(fail(role, key, f'Unit {parameter.unit!r} is not valid for {key}',
                                     f'Use one of: {", ".join(sorted(allowed))}.'))
    if config.solver.get('dt_s') != 0.002 or config.solver.get('method') != 'Cummins-Newmark / RK4':
        findings.append(fail('solver', 'dt_s', 'Only the existing 0.002 s RK4 / 0.02 s Cummins solver is executable',
                             'Do not invent another integrator.'))
    try:
        config.restored_project().validate_project(executable=True)
    except (ValueError, TypeError) as exc:
        findings.append(fail('project', 'payload', str(exc), 'Fix the captured project. It was not replaced with a template.'))
    if config.binding == 'SIMULATION_CONFIGURATION' and not config.simulation_configuration:
        findings.append(fail('binding', 'simulation_configuration', 'Captured configuration is missing',
                             'Import the configuration again.'))
    return findings


def science_blockers(findings: list[Finding]) -> list[Finding]:
    return [item for item in findings if item.status == 'FAIL' and item.component != 'watch']


def assert_runnable(config: EngineeringConfiguration) -> list[Finding]:
    findings = validate_configuration(config)
    blockers = science_blockers(findings)
    if blockers:
        raise ConfigurationError(blockers)
    return findings
