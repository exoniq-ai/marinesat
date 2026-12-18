"""Recompute component evidence without modifying earlier milestone artifacts."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from marine_sat_sim.application.project import load_project,new_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import read_rows,write_csv
from marine_sat_sim.components.catalog import generic_catalog,assembly_for
from marine_sat_sim.components.service import health
from marine_sat_sim.experiments.store import atomic_json

ROOT=Path(__file__).resolve().parents[1];OUT=ROOT/'outputs/milestone_0_5_1'

def run():
    old=ROOT/'outputs/gui_milestone_0_4_1'
    p=load_project(old/'physics_reference.msatproj')
    before=read_rows(old/'physics_before.csv')
    after=SimulationEngine(p.dt_s,p.duration_s).run(build_scenario(p))
    frozen=json.loads((OUT/'baseline_hashes.json').read_text(encoding='utf-8'))
    changed=[name for name,digest in frozen.items() if not (ROOT/name).is_file() or hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=digest]
    write_csv(OUT/'physics_after.csv',after)
    physics=dict(exact=before==after,rows=len(after),channels=len(after[0]),max_difference=max(abs(float(x[k])-float(y[k])) for x,y in zip(before,after) for k in x),changed_previous_outputs=changed)
    atomic_json(OUT/'physics_regression.json',physics)
    tests=ET.parse(OUT/'current_pytest.xml').getroot().find('testsuite').attrib
    atomic_json(OUT/'test_report.json',tests)
    catalog=generic_catalog();atomic_json(OUT/'demo_catalog/catalog.json',catalog.model_dump(mode='json'))
    assembly=assembly_for(new_project())
    atomic_json(OUT/'compatibility_report.json',{key:value.model_dump(mode='json') for key,value in health(assembly).items()})
    atomic_json(OUT/'component_binding_report.json',dict(definitions={d.id:[p.model_dump(mode='json') for p in d.parameter_set.parameters] for d in catalog.definitions.values()},test_evidence='component_tests.xml: test_motor_replacement_changes_physics_not_waves, test_lower_rotor_inertia_binds_actual_rigid_body, test_sensor_and_gear_binding',physical_validation='PENDING'))
    summary=dict(pytest=tests,physics=physics,visual_fidelity='OPEN',milestone_acceptance='PENDING comprehensive gate audit')
    atomic_json(OUT/'verification_summary.json',summary)
    print(json.dumps(summary,indent=2))
    assert physics['exact'] and not changed
    assert tests['failures']=='0' and tests['errors']=='0'

if __name__=='__main__':run()
