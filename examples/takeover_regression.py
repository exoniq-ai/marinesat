"""Fresh takeover evidence; never overwrite the historical controls."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from marine_sat_sim.application.project import load_project
from marine_sat_sim.application.service import build_scenario, telemetry
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import read_rows

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT/'outputs/takeover_20260920'


def run():
    test = ET.parse(OUT/'pytest_portable.xml').getroot().find('testsuite').attrib
    frozen = json.loads((ROOT/'outputs/milestone_0_5_1/v2/baseline_hashes.json').read_text())
    changed = [name for name, sha in frozen.items()
               if hashlib.sha256((ROOT/name).read_bytes()).hexdigest() != sha]
    project = load_project(ROOT/'outputs/geo_tracking/turksat5b.msatproj')
    actual = [telemetry(row) for row in SimulationEngine(project.dt_s, project.duration_s).run(build_scenario(project))]
    comparisons = []
    for path in sorted((ROOT/'outputs/geo_tracking/experiments').glob('*/runs/*/payload/*/results.csv')):
        expected = read_rows(path)
        columns = set(expected[0])
        supported = columns <= set(actual[0])
        exact = (len(actual) == len(expected) and supported and
                 all(all(row[k] == ref[k] for k in columns) for row, ref in zip(actual, expected)))
        comparisons.append(dict(control=path.relative_to(ROOT).as_posix(), rows=len(expected),
                                preserved_channels=len(columns), exact=exact,
                                missing_channels=sorted(columns-set(actual[0]))))
    numerical = json.loads((OUT/'scientific/regression.json').read_text())
    report = dict(pytest=dict(tests=int(test['tests']), failures=int(test['failures']),
                             errors=int(test['errors']), skipped=int(test['skipped'])),
                  frozen_physics=numerical['frozen_physics'], geo_metrics=numerical['geo_2s'],
                  saveload=numerical['saveload'], original_geo_channel_comparisons=comparisons,
                  hash_locked_file_count=len(frozen), changed_files=changed,
                  science_changed=False, native_interface_checks='Historical only; not rerun',
                  disclaimer='Software regression only; not physical validation')
    with (OUT/'verified_baseline.json').open('x', encoding='utf-8') as stream:
        json.dump(report, stream, indent=2)
    print(json.dumps(report, indent=2))
    assert not changed and comparisons and all(x['exact'] for x in comparisons)
    assert test['failures'] == test['errors'] == test['skipped'] == '0'


if __name__ == '__main__':
    run()
