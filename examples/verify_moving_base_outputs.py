"""Check saved v0.2 evidence and v0.1 hashes before declaring software completion."""
import json
import xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np
from marine_sat_sim.data.moving_base_report import baseline_hashes,read_rows

def main() -> None:
    folder=Path('outputs/moving_base_demo')
    def load(name): return json.loads((folder/name).read_text(encoding='utf-8'))
    metadata=load('metadata.json'); comparison=load('comparison_with_v0_1.json')
    convergence=load('convergence.json'); energy=load('energy_validation.json'); ablation=load('base_on_off.json')
    coverage=load('coverage.json')['totals']
    suites=ET.parse(folder/'pytest.xml').getroot().findall('testsuite')
    counts={key:sum(int(s.get(key,0)) for s in suites) for key in ['tests','failures','errors','skipped']}
    rows=read_rows(folder/'results.csv'); times=np.array([r['time_s'] for r in rows])
    checks=dict(tests_pass=counts['tests']>=61 and counts['failures']==counts['errors']==counts['skipped']==0,
        baseline_preserved=baseline_hashes(Path('outputs/synthetic_integration_demo'))==comparison['baseline_hashes_before'],
        samples=len(rows)==30001 and times[0]==0 and times[-1]==60,
        uniform_dt=bool(np.allclose(np.diff(times),.002,atol=1e-12,rtol=0)),
        finite=all(np.isfinite(float(v)) for r in rows for v in r.values()),
        plots=len(list(folder.glob('*.png')))==14,units=set(metadata['column_units'])==set(rows[0]),
        convergence=convergence['passed'],energy=energy['passed'],
        same_ablation_demand=ablation['target_demand_max_difference_rad']==0,
        base_current_response=all(ablation['difference'][a+'_rms_current_difference_A']>1e-3 for a in ['az','el']),
        synthetic=all(b['source']=='synthetic' for b in metadata['configuration']['rigid_bodies']))
    checks={k:bool(v) for k,v in checks.items()}
    result=dict(status='SOFTWARE COMPLETE / PHYSICAL VALIDATION PENDING' if all(checks.values()) else 'INCOMPLETE',
        checks=checks,tests=counts,coverage_percent=coverage['percent_covered'],
        statement_coverage_percent=coverage['percent_statements_covered'],branch_coverage_percent=coverage['percent_branches_covered'],
        samples=len(rows),columns=len(rows[0]),outputs_directory=str(folder))
    (folder/'acceptance.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print(json.dumps(result,indent=2))
    if not all(checks.values()): raise SystemExit('Saved-output acceptance failed')

if __name__=='__main__': main()
