"""Fresh runtime milestone evidence; never overwrite historical references."""
import hashlib,json
from pathlib import Path
import xml.etree.ElementTree as ET
import next7_0_regression as regression
from marine_sat_sim.application.service import build_scenario,telemetry
from marine_sat_sim.application.project import load_project
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import read_rows

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'outputs/runtime_vessel_20260922'
suite=ET.parse(OUT/'pytest.xml').getroot().find('testsuite').attrib
assert suite['failures']==suite['errors']==suite['skipped']=='0'
regression.OUT=OUT/'scientific'
report=regression.run(int(suite['tests']))
locks=json.loads((ROOT/'outputs/milestone_0_5_1/v2/baseline_hashes.json').read_text())
changed=[name for name,digest in locks.items() if hashlib.sha256((ROOT/name).read_bytes()).hexdigest()!=digest]
project=load_project(ROOT/'outputs/geo_tracking/turksat5b.msatproj')
actual=[telemetry(row) for row in SimulationEngine(project.dt_s,project.duration_s).run(build_scenario(project))]
controls=[]
for path in sorted((ROOT/'outputs/geo_tracking/experiments').glob('*/runs/*/payload/*/results.csv')):
    expected=read_rows(path)
    exact=len(actual)==len(expected) and all(all(row.get(k)==v for k,v in ref.items()) for row,ref in zip(actual,expected))
    controls.append(dict(path=path.relative_to(ROOT).as_posix(),rows=len(expected),channels=len(expected[0]),exact=exact))
with (OUT/'verified_baseline.json').open('x',encoding='utf-8') as stream:
    json.dump(dict(regression=report,locked_files=len(locks),changed_files=changed,geo_controls=controls),stream,indent=2)
assert not changed and controls and all(c['exact'] for c in controls)
print('LOCKED_FILES',len(locks),'CHANGED',len(changed),'GEO_EXACT',len(controls))
