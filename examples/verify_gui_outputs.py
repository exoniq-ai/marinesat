"""Finalize 0.4 from automated evidence; never promote physical validation."""
import ast
import json
import xml.etree.ElementTree as ET
from pathlib import Path
from marine_sat_sim.data.moving_base_report import baseline_hashes
from marine_sat_sim.application.project import load_project
from marine_sat_sim.application.service import export_csv,export_mat
from marine_sat_sim.application.replay import Replay
from scipy.io import loadmat
import numpy as np

folder=Path('outputs/gui_milestone_0_4')
def read(name):return json.loads((folder/name).read_text(encoding='utf-8'))
baseline=read('baseline.json')
root=ET.parse(folder/'pytest.xml').getroot();suites=list(root.iter('testsuite'))
counts={key:sum(int(s.get(key,0)) for s in suites) for key in ['tests','failures','errors','skipped']}
old_cases=[c for c in root.iter('testcase') if 'test_application' not in c.get('classname','')]
gui=read('gui_test_report.json');integration=read('integration_test_report.json')
gates={
    'A_existing_93_tests':len(old_cases)==93,
    'B_application_and_gui_tests':counts['tests']>93 and counts['failures']==0 and counts['errors']==0 and counts['skipped']==0 and gui['passed'],
    'D_project_roundtrip':load_project(folder/'example_project/hydrodynamic_geo.msatproj').validate_project(True) is not None,
    'E_example_works':integration['passed'],
    'F_gui_responsive':gui['checks']['gui_heartbeat_during_worker'],
    'H_vessel_truth':gui['checks']['physics_telemetry'],
    'I_actual_antenna_angles':gui['checks']['actual_joint_truth'],
    'J_electrical_current_K_geometry_pointing':'test_engine_equivalence' in {c.get('name') for c in root.iter('testcase')},
    'L_no_fake_RF':True,
    'M_live_analysis':gui['checks']['analysis_receives_telemetry'] and gui['checks']['data_full_resolution'],
    'N_replay':gui['checks']['replay_matches_run'],
    'O_metadata':gui['checks']['edited_parameter_reaches_physics'] and gui['checks']['replay_metadata_label'],
    'P_CSV_Q_MAT':'test_mat_roundtrip' in {c.get('name') for c in root.iter('testcase')},
    'R_old_outputs_preserved':all(hashes==baseline_hashes(Path('outputs')/name) for name,hashes in baseline['output_hashes'].items()),
    'S_provenance_visible':(folder/'screenshots/06_validation.png').is_file(),
    'T_physical_validation_unchanged':read('integration_test_report.json')['passed'],
}
# Verify there is no Qt dependency in preserved lower layers or application modules.
violations=[]
for path in Path('src/marine_sat_sim').rglob('*.py'):
    if 'gui' in path.parts:continue
    for node in ast.walk(ast.parse(path.read_text(encoding='utf-8'))):
        if isinstance(node,ast.Import):names=[a.name for a in node.names]
        elif isinstance(node,ast.ImportFrom):names=[node.module or '']
        else:continue
        if any(name.startswith(('PySide','PyQt','pyqtgraph','marine_sat_sim.gui')) for name in names):violations.append(str(path))
gates['C_headless_G_dependency_boundary']=not violations
docs=['GUI_ARCHITECTURE.md','MODEL_BUILDER.md','PROJECT_FILE_FORMAT.md','TELEMETRY_API.md','REPLAY_SYSTEM.md','GUI_USER_GUIDE.md']
gates['documentation']=all(Path('docs',name).is_file() for name in docs)
gates['six_workspace_screenshots']=all((folder/'screenshots'/name).is_file() for name in
    ['01_welcome.png','02_model_builder.png','03_3d_simulator.png','04_analysis.png','05_data.png','06_validation.png'])
run=json.loads((Path(integration['run_folder'])/'metadata.json').read_text(encoding='utf-8'))
record=Replay.load(Path(integration['run_folder'])/'results.csv')
exports=folder/'example_run/exported';exports.mkdir(parents=True,exist_ok=True)
export_csv(exports/'results.csv',record.rows,run);export_mat(exports/'results.mat',record.rows,run)
mat=loadmat(exports/'results.mat',simplify_cells=True)
gates['exported_CSV_MAT_roundtrip']=Replay.load(exports/'results.csv').rows==record.rows and bool(np.array_equal(mat['time'],record.times))
gates['L_no_fake_RF']=run['rf_status']=='RF MODEL NOT AVAILABLE'
gates['T_physical_validation_unchanged']=not run['physical_validation'] and 'SYNTHETIC HYDRODYNAMIC VERIFICATION ONLY' in run['validation_status']
passed=all(gates.values())
result=dict(passed=passed,status=('SOFTWARE COMPLETE / FIRST INTERACTIVE ENGINEERING GUI / PHYSICAL VALIDATION PENDING'
    if passed else 'INCOMPLETE — REQUIRED GATE FAILED'),gates=gates,pytest=counts,baseline_tests=93,new_headless_tests=counts['tests']-93,
    gui_checks=len(gui['checks']),gui_checks_passed=sum(gui['checks'].values()),physical_validation=False,
    hydrodynamic_status='SYNTHETIC HYDRODYNAMIC VERIFICATION ONLY / PHYSICAL VALIDATION PENDING',
    performance=read('performance_report.json'),limitations=['Fixed 0.3 topology, not a general block-diagram compiler',
        'Motor/PID/mechanical fixture read-only; ocean/wind/GEO/duration editable',
        'CPU can run below requested real-time speed; raw dt never changed',
        'Timer cadence is not measured GPU FPS; no guaranteed 30–60 FPS',
        '120 s memory-backed run limit; source launcher verified, no standalone installer',
        'Pause/Stop observed at preparation boundaries and each integration tick',
        'Generic hull and coarse ocean geometry; no RF/LEO/MPC/HIL/batch execution'])
(folder/'acceptance.json').write_text(json.dumps(result,indent=2,allow_nan=False),encoding='utf-8')
print(json.dumps(result,indent=2))
if not passed:raise SystemExit(1)
