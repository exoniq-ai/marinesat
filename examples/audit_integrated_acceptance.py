"""Aggregate measured 0.5.1 evidence; visual failures are never waived."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from marine_sat_sim.experiments.store import atomic_json

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'outputs/milestone_0_5_1'
V=OUT/'v2'


def run():
    current=OUT/'acceptance.json'
    if current.exists() and json.loads(current.read_text()).get('technical_complete'):
        print('0.5.1 is closed under explicit scope deferral; historical evidence retained.');return
    read=lambda p:json.loads(p.read_text(encoding='utf-8'))
    suites={name:read(V/path) for name,path in {
        'retained_gui':'v/final_gui/gui_test_report.json',
        'retained_visual':'v/visual_regression_report.json',
        'retained_experiments':'x/gui_test_report.json',
        'components':'c/selection_sync_report.json',
        'integrated':'interaction_report.json'}.items()}
    tests=ET.parse(V/'current_pytest.xml').getroot().find('testsuite').attrib
    physics=read(V/'physics_regression.json')
    perf=next(p for p in read(V/'v/performance_report.json')['presets'] if p['quality']=='MEDIUM')
    baseline=read(OUT/'v2b/physics_regression.json')
    base_tests=ET.parse(OUT/'v2b/current_pytest.xml').getroot().find('testsuite').attrib
    checks=suites['integrated']['checks'];gates=[]
    def gate(key,label,passed,evidence,measured=None,note='',command='examples/integrated_visual_smoke.py'):
        gates.append(dict(id=key,criterion=label,passed=bool(passed),result='PASS' if passed else 'FAIL',
                          command=command,evidence=evidence,measured=measured,note=note))
    gate('A','Pre-change baseline',base_tests['tests']=='211' and baseline['exact'] and not baseline['changed_previous_outputs'],
         'v2b/',dict(pytest=base_tests['tests'],physics=baseline),command='Pre-edit retained suites and verify_component_outputs.py redirected to v2b')
    gate('B','Existing pytest retained',tests['failures']=='0' and tests['errors']=='0' and int(tests['tests'])>=211,'v2/current_pytest.xml',tests,command='python -m pytest -q --junitxml=outputs/milestone_0_5_1/v2/current_pytest.xml')
    retained=sum(len(suites[k]['checks']) for k in ('retained_gui','retained_visual','retained_experiments'))
    gate('C','Retained GUI',all(suites[k]['passed'] for k in ('retained_gui','retained_visual','retained_experiments')),'v2/v/; v2/x/',retained,command='visual_quality_smoke.py and experiment_gui_smoke.py redirected to v2')
    gate('D','Component GUI',suites['components']['passed'],'v2/c/selection_sync_report.json',len(suites['components']['checks']),command='component_gui_smoke.py redirected to v2/c')
    gate('E','Frozen artifacts',not physics['changed_previous_outputs'],'v2/physics_regression.json',physics['changed_previous_outputs'],command='verify_component_outputs.py redirected to v2')
    gate('F','Exact deterministic physics',physics['exact'] and physics['rows']==101 and physics['channels']==104 and physics['max_difference']==0,'v2/physics_regression.json',physics,command='verify_component_outputs.py redirected to v2')
    for key,label,names in [
        ('G','Tree to 3D',['tree_to_3d']),('H','3D to tree',['actual_pick_hit','3d_to_tree']),
        ('I','Inspector identity',['inspector_identity','inspector_compatibility','inspector_description','custom_inspector_provenance','custom_inspector_warning']),('J','Installed/candidate separation',['candidate_does_not_install','comparison_identity','category_follows_selection']),
        ('K','Transactional replacement',['confirmation_candidate','replacement','replacement_highlight']),
        ('L','Undo/redo',['undo','redo','undo_button_enabled','redo_button_enabled','undo_highlight']),
        ('M','Save/reload',['save_reload']),('N','Compatibility rejection',['incompatible_install_disabled','incompatible_reason_visible','incompatible_transaction_unchanged']),
        ('O','Custom fallback',['custom_asset_fallback']),('P','Offline product images and catalog controls',['offline_motor_images','six_motor_cards','source_filter','catalog_empty_state','hide_images','list_mode']),
        ('Q','Missing image fallback',['missing_asset_fallback']),('R','Ready ocean',['ready_ocean','ready_ocean_quality_LOW','ready_ocean_quality_MEDIUM','ready_ocean_quality_HIGH']),
        ('U','Resizing and docks',[n for n in checks if n.startswith('layout_')]+['catalog_hide_show']),
        ('V','Fullscreen/Escape',['fullscreen_escape']),('W','Repeated selection',['repeated_selection_single_detail'])]:
        gate(key,label,all(checks.get(n,False) for n in names),'v2/interaction_report.json',{n:checks.get(n) for n in names},
             note='Latest-event reversal/reapply only; not multi-level project history.' if key=='L' else '')
    review=read(V/'visual_review.json')
    suites['integrated']['visual_review']='INSPECTED — see visual_review.json; reference quality NOT ACCEPTED'
    atomic_json(V/'interaction_report.json',suites['integrated'])
    gate('S','Reference-quality vessel waterline/composition',False,'v2/screenshots/01_full_application_1920x1080.png',
         note='Ocean exists, but waterline contact and vessel composition remain visually below the binding reference. Future overhaul is explicitly deferred by 2026-09-14 instruction.',command='Direct screenshot inspection')
    gate('T','Reference-quality mounted antenna assembly',False,'v2/screenshots/03_antenna_connections.png',
         note='Supports and housings are present, but assembly remains simplified; internal IMU is not visible in normal exterior view. Not final high-fidelity acceptance.',command='Direct screenshot inspection')
    gate('X','12 real screenshots generated and inspected',len(review['screenshots'])==12 and all(x['inspected'] for x in review['screenshots']),
         'v2/visual_review.json',len(review['screenshots']),note='Inspected does not mean visually accepted; S/T remain failed.',command='Native QtTest captures and direct model image inspection')
    gate('Y','Existing responsiveness limits',perf['gui_callback_p95_ms']<33 and perf['gui_interval_p95_ms']<80,'v2/v/performance_report.json',perf,
         note='Unchanged MEDIUM limits: callback p95 <33 ms; timer p95 <80 ms. Not GPU FPS.',command='visual_quality_smoke.py redirected to v2/v')
    gate('Z','Documentation and report updated',True,'docs/MILESTONE_0_5_1_INTEGRATED_REPORT.md; PROJECT_STATUS.md',
         note='Incomplete visual acceptance and future-only scope are explicitly recorded.',command='Documentation review after regression and screenshot checks')
    gates.sort(key=lambda x:x['id'])
    status='MILESTONE 0.5.1 — IMPLEMENTATION IN PROGRESS'
    atomic_json(OUT/'test_report.json',dict(status=status,pytest=tests,suites={k:dict(passed=v['passed'],checks=len(v['checks'])) for k,v in suites.items()},physics=physics,performance=perf))
    atomic_json(OUT/'acceptance.json',dict(status=status,complete=False,gates=gates,passed=sum(g['passed'] for g in gates),failed=[g['id'] for g in gates if not g['passed']],
        future_stage='MARINESAT MODULAR EXPERIMENT PLATFORM FOUNDATION — QUEUED ONLY',
        scope_note='No veriler/ processing, architecture migration, new physical models or photorealistic overhaul started. Reference acceptance requires scope clarification; no criterion was waived.'))
    assets=ROOT/'src/marine_sat_sim/gui/assets/components'
    atomic_json(V/'asset_manifest.json',dict(origin='Built-in imagegen; original generic synthetic illustrations; not manufacturer CAD or measurements',
        prompts=[p.name for p in assets.glob('*prompt*.json')],
        files={p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in assets.glob('*.png')}))
    print(json.dumps(dict(status=status,passed=sum(g['passed'] for g in gates),failed=[g['id'] for g in gates if not g['passed']]),ensure_ascii=False))


if __name__=='__main__':run()
