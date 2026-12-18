"""The only compiler GUI Run is allowed to use."""
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.engineering.models import EngineeringConfiguration
from marine_sat_sim.engineering.validation import assert_runnable


def _apply_role_overrides(scenario, overrides: dict) -> None:
    """Apply an explicit operator edit. Absent roles are left as build_scenario produced them."""
    from marine_sat_sim.control.pid import PIDParameters
    from marine_sat_sim.components.binding import motor_parameters
    from marine_sat_sim.motors.limits import CurrentSpeedLimiter, LimitParameters
    if 'controller' in overrides:
        for controller in scenario.controllers:
            values = controller.parameters.model_dump()
            values.update(overrides['controller'])
            controller.parameters = PIDParameters(**values)
    for index, axis in enumerate(('az', 'el')):
        role = axis + '_motor'
        if role not in overrides:
            continue
        motor = scenario.axes[index].motor
        current = {
            'R': motor.parameters.resistance_ohm,
            'L': motor.parameters.inductance_H,
            'Kt': motor.parameters.kt_Nm_A,
            'Ke': motor.parameters.ke_V_s_rad,
            'J_rotor': motor.parameters.inertia_kg_m2,
            'B': motor.parameters.damping_Nm_s,
            'voltage_limit': motor.parameters.voltage_limit_V,
            'current_limit': motor.limiter.parameters.current_limit_A,
            'speed_limit': motor.limiter.parameters.speed_limit_rad_s,
        }
        current.update(overrides[role])
        motor.parameters = motor_parameters(current)
        motor.limiter = CurrentSpeedLimiter(
            LimitParameters(current_limit_A=current['current_limit'], speed_limit_rad_s=current['speed_limit']),
            motor.parameters)


def compile_scenario(config: EngineeringConfiguration):
    """Validate, then bind once. PROJECT_NATIVE uses the historical scenario builder unchanged."""
    assert_runnable(config)
    if config.binding == 'SIMULATION_CONFIGURATION':
        from marine_sat_sim.parametric.assembly import compile_configuration
        from marine_sat_sim.parametric.models import SimulationConfiguration
        captured = SimulationConfiguration.model_validate(config.simulation_configuration)
        if config.role_overrides:
            raise ValueError('Role overrides on a captured SimulationConfiguration are not a second binder. Edit that configuration and import it again.')
        return compile_configuration(captured)
    project = config.restored_project()
    scenario = build_scenario(project)
    if config.role_overrides:
        _apply_role_overrides(scenario, config.role_overrides)
    return scenario
