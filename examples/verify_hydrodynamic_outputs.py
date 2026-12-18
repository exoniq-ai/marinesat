"""Finalize acceptance only from produced evidence and a clean full pytest report."""
import json
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from marine_sat_sim.data.moving_base_report import baseline_hashes, read_rows

folder = Path('outputs/hydrodynamic_seakeeping_demo')
def read(name): return json.loads((folder/name).read_text(encoding='utf-8'))
required = ['results.csv','metadata.json','hydrodynamic_dataset_summary.json','rao_results.csv',
    'spectral_response.csv','convergence.json','frequency_time_validation.json','spectral_time_validation.json',
    'sea_state_sweep.json','wave_components.csv','synthetic_oscillators.npz']
gates = {f'file_{name}':(folder/name).is_file() for name in required}
tests = ET.parse(folder/'pytest.xml').getroot()
suites = list(tests.iter('testsuite'))
counts = {key:sum(int(s.get(key,0)) for s in suites) for key in ['tests','failures','errors','skipped']}
testcases = list(tests.iter('testcase'))
legacy_count = sum('test_hydrodynamics' not in case.get('classname','') for case in testcases)
gates['original_61_tests'] = legacy_count == 61
gates['new_tests'] = counts['tests'] > 61 and counts['failures']==0 and counts['errors']==0 and counts['skipped']==0
for name in ['convergence.json','frequency_time_validation.json','spectral_time_validation.json']:
    gates[name] = read(name)['passed']
before = read('baseline_hashes.json')
gates['old_outputs_preserved'] = all(before[name]==baseline_hashes(Path('outputs')/name) for name in before)
gates['17_plots'] = len(list(folder.glob('*.png'))) == 17
rows = read_rows(folder/'results.csv')
gates['finite_results'] = len(rows)==10001 and all(np.isfinite(float(v)) for row in rows for v in row.values())
gates['three_sea_states'] = len(read('sea_state_sweep.json')) == 3
gates['provenance'] = read('hydrodynamic_dataset_summary.json')['metadata']['source'] == 'synthetic'
gates['motor_electrical_state'] = all(np.isclose(r[f'{axis}_motor_torque_Nm'], .2*r[f'{axis}_motor_current_A'])
    for r in rows for axis in ['az','el'])
gates['documentation'] = all(Path('docs',name).is_file() for name in ['HYDRODYNAMIC_SEAKEEPING.md',
    'HYDRODYNAMIC_DATA_FORMAT.md','HYDRODYNAMIC_IMPORT_GUIDE.md','INTERNAL_HYDRODYNAMICS_ROADMAP.md'])
coverage = read('coverage.json')['totals']
passed = all(gates.values())
result = dict(passed=passed, status=('SOFTWARE IMPLEMENTED / SYNTHETIC HYDRODYNAMIC VERIFICATION ONLY / PHYSICAL VALIDATION PENDING'
    if passed else 'INCOMPLETE: ACCEPTANCE GATE FAILED'), gates=gates, tests=counts, legacy_tests=legacy_count,
    coverage=dict(combined_percent=coverage['percent_covered'], statements=coverage['num_statements'],
        covered_statements=coverage['covered_lines'], branches=coverage['num_branches'], covered_branches=coverage['covered_branches']),
    physics_validation=False, benchmark_type='analytic synthetic oscillator verification, not a public hull benchmark')
(folder/'acceptance.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
print(json.dumps(result,indent=2))
if not passed: raise SystemExit(1)
