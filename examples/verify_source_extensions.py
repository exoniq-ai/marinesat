"""Fresh regression evidence for additive reference/validation modules."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from marine_sat_sim.application.project import load_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import read_rows, write_csv

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'outputs/source_acquisition'

def run():
    reference=ROOT/'outputs/gui_milestone_0_4_1'
    project=load_project(reference/'physics_reference.msatproj')
    expected=read_rows(reference/'physics_before.csv')
    actual=SimulationEngine(project.dt_s,project.duration_s).run(build_scenario(project))
    write_csv(OUT/'physics_after.csv',actual)
    frozen=json.loads((ROOT/'outputs/milestone_0_5_1/v2/baseline_hashes.json').read_text())
    changed=[path for path,digest in frozen.items() if hashlib.sha256((ROOT/path).read_bytes()).hexdigest()!=digest]
    inventory=json.loads((ROOT/'outputs/foundation_phase_1/data_inventory.json').read_text())
    original_changed=[item['path'] for item in inventory if hashlib.sha256((ROOT/item['path']).read_bytes()).hexdigest()!=item['sha256']]
    tests=ET.parse(OUT/'pytest.xml').getroot().find('testsuite').attrib
    report=dict(pytest=tests,physics_exact=actual==expected,rows=len(actual),channels=len(actual[0]),
        frozen_changed=changed,original_data_changed=original_changed,
        scope='Current extension checkpoint; numerical regression, not physical model validation',
        gui_evidence=json.loads((OUT/'gui_identity.json').read_text()) if (OUT/'gui_identity.json').exists()
            else 'Previous 143 native checks retained in foundation_phase_1')
    (OUT/'verification.json').write_text(json.dumps(report,indent=2),encoding='utf-8')
    assert actual==expected and not changed and not original_changed
    assert tests['failures']=='0' and tests['errors']=='0'
    print(json.dumps(report,indent=2))

if __name__=='__main__':run()
