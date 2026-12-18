"""Single execution entry for operator runs."""
from pathlib import Path
from marine_sat_sim.engineering.compiler import compile_scenario
from marine_sat_sim.engineering.importer import import_simulation_configuration
from marine_sat_sim.engineering.validation import assert_runnable


def compile_parametric(config):
    """GUI component-library Run. One validation, one compile."""
    engineering = import_simulation_configuration(config)
    assert_runnable(engineering)
    return compile_scenario(engineering)


def execute_parametric_run(config, folder: Path):
    from marine_sat_sim.parametric.runs import run_configuration
    scenario = compile_parametric(config)
    return run_configuration(config, folder, scenario=scenario)
