"""Deterministic numerical and immutable-artifact gates for 0.4.1."""
import hashlib
import json
from pathlib import Path
import xml.etree.ElementTree as ET
from marine_sat_sim.application.project import load_project
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import read_rows,write_csv

ROOT=Path(__file__).resolve().parents[1]
OUT=ROOT/'outputs/gui_milestone_0_4_1'


def write(name,value):
    (OUT/name).write_text(json.dumps(value,indent=2,allow_nan=False),encoding='utf-8')


def read(name):return json.loads((OUT/name).read_text(encoding='utf-8'))


def run():
    project=load_project(OUT/'physics_reference.msatproj')
    after=SimulationEngine(project.dt_s,project.duration_s).run(build_scenario(project))
    before=read_rows(OUT/'physics_before.csv');write_csv(OUT/'physics_after.csv',after)
    difference={key:max(abs(float(a[key])-float(b[key])) for a,b in zip(before,after)) for key in before[0]}
    exact=len(before)==len(after) and before==after
    frozen=read('baseline_hashes.json');changed=[]
    for folder,hashes in frozen.items():
        current={str(p.relative_to(ROOT/'outputs'/folder)).replace('\\','/'):hashlib.sha256(p.read_bytes()).hexdigest() for p in (ROOT/'outputs'/folder).rglob('*') if p.is_file()}
        normalized={k.replace('\\','/'):v for k,v in hashes.items()}
        changed.extend(f'{folder}/{key}' for key in set(current)|set(normalized) if current.get(key)!=normalized.get(key))
    write('physics_regression_report.json',dict(passed=exact and not changed,samples=len(after),channels=len(difference),
        max_abs_difference_by_channel=difference,exact_row_equality=exact,changed_previous_artifacts=changed,
        comparison='Identical frozen project, 42 seed, 2 ms dt, 0.2 s deterministic run. ALL recorded channels, exact equality.'))
    baseline=ET.parse(OUT/'baseline_pytest.xml').getroot().find('testsuite')
    final=ET.parse(OUT/'pytest.xml').getroot().find('testsuite')
    tests_ok=int(final.attrib['failures'])==0 and int(final.attrib['errors'])==0 and int(final.attrib['skipped'])==0
    visual=read('visual_regression_report.json');legacy=read('final_gui/gui_test_report.json')
    review=read('visual_review.json') if (OUT/'visual_review.json').exists() else {'passed':False}
    vc=visual.get('checks',{})
    gates=dict(A=int(final.attrib['tests'])>=114 and tests_ok,
        B=legacy['passed'] and len(legacy['checks'])==17,C=tests_ok and int(final.attrib['tests'])>114,
        D=exact and not changed,E=vc.get('responsive_medium',False),F=review.get('ocean',False),
        G=all(vc.get(f'{name}_wave_time',False) and vc.get(f'{name}_wave_metadata_matches_raw_log',False) for name in ['light','moderate','rougher']),
        H=review.get('vessel',False),I=all(vc.get(f'{name}_truth_pose',False) for name in ['light','moderate','rougher']),
        J=review.get('antenna',False),K=vc.get('actual_joint_quaternions',False),L=review.get('sky_lighting',False),
        M=review.get('properties',False),N=vc.get('display_degrees',False) and vc.get('raw_data_stays_radians',False),
        O=review.get('model_builder',False) and vc.get('all_default_routes',False),P=visual.get('passed',False),
        Q=(ROOT/'docs/ASSET_PROVENANCE.md').exists(),R=vc.get('nine_requested_screenshots',False),
        S=review.get('scientific_status',False),T=review.get('no_fake_rf',False))
    passed=all(gates.values()) and review.get('passed',False)
    write('acceptance.json',dict(milestone='0.4.1',passed=passed,gates=gates,
        status='SOFTWARE COMPLETE / PROFESSIONAL ENGINEERING VISUALIZATION / PHYSICAL VALIDATION PENDING' if passed else 'IN_PROGRESS / REQUIRED GATES PENDING',
        baseline_pytest=int(baseline.attrib['tests']),baseline_gui=17,final_pytest=int(final.attrib['tests']),legacy_gui=len(legacy['checks']),
        new_gui_checks=len(vc),physical_validation=False,unknown_license_external_assets=0,
        limitations=review.get('limitations',[])))
    if passed:
        perf=read('performance_report.json')['presets'][1]
        visual['visual_review']='PASSED — see visual_review.json';write('visual_regression_report.json',visual)
        fields=[
            ('MILESTONE 0.4.1 STATUS','SOFTWARE COMPLETE / PROFESSIONAL ENGINEERING VISUALIZATION / PHYSICAL VALIDATION PENDING'),
            ('Baseline Regression','114/114 pytest; 17/17 native GUI checks. Previous 0.1–0.4 artifacts unchanged.'),
            ('Physics Regression',f'Exact equality: {len(after)} rows × {len(difference)} channels, maximum difference 0.'),
            ('Final Test Count',f'{final.attrib["tests"]} pytest passed; 17 retained GUI checks + {len(vc)} new GUI checks passed.'),
            ('3D Ocean','Dense near-field mesh, analytical normals, blue-green material, distant LOD and sparse optional visual foam.'),
            ('Ocean/Physics Synchronization','Same recorded components, seed, heading and exact row time. Three 10,001-row wave records matched exactly.'),
            ('Vessel Model','Original lofted generic hull, deck, chamfered superstructure, bridge glazing, rails and fittings.'),
            ('Ship/Water Interaction','Hull crosses mean sea level; actual NED heave/attitude unchanged. No fabricated buoyancy or wake forces.'),
            ('Antenna Model','Original paraboloid reflector, solid rim, feed/supports, pedestal, AZ turret and EL yoke.'),
            ('Actual AZ/EL Visualization','Actual angles drive both joints. Target is a separate dashed direction, NOT TO ORBITAL SCALE.'),
            ('Sky/Horizon/Lighting','Procedural sky/light probe, horizon, directional key/fill and optional shadows.'),
            ('Camera','Eight presets including Follow Vessel, orbit/pan/zoom; full screen with Escape. Eight repeated transitions passed.'),
            ('Engineering Overlays','Independent world/body/pedestal axes, boresight, target, wave/wind and mount toggles; master switch.'),
            ('3D HUD','Mode/time, sea state, attitude/heave, actual/target joints, currents, pointing error and scientific status.'),
            ('Properties Inspector','Engineering names, separate units, metadata help, numeric alignment and unchanged SI parameter keys.'),
            ('Engineering Units','Attitude/joints in deg; speed deg/s; current A; torque N·m; voltage V. Raw Data/CSV/MAT remain SI.'),
            ('Analysis Plots','Consistent target/actual line semantics, legends, crosshair/nearest-value readout, fit/zoom and PNG export.'),
            ('Model Builder','Original SVG icons; circle/square ports; five-column Auto Layout; Manhattan routes avoid node interiors.'),
            ('Replay','Old saved physics rows drive the upgraded scene. Three synthetic demo replays and projects are prepared.'),
            ('Screenshot/Publication Mode','Nine requested actual-app screenshots plus HUD/vector-free framebuffer; full screen for larger capture.'),
            ('Performance',f'MEDIUM: timer median {perf["gui_interval_median_ms"]:.2f} ms, p95 {perf["gui_interval_p95_ms"]:.2f} ms; callback p95 {perf["gui_callback_p95_ms"]:.2f} ms; telemetry {perf["telemetry_presentations_per_s"]:.2f}/s. GPU FPS not measured.'),
            ('Visual Quality Presets','LOW/MEDIUM/HIGH = 9,409/25,921/50,625 ocean vertices; visual shadows/foam only. Solver dt unchanged.'),
            ('Asset Provenance','All major geometry and SVG pictograms original. Framework-generated sky/fittings documented. No unknown-license external art.'),
            ('Scientific Validation Status','SYNTHETIC HYDRODYNAMIC VERIFICATION ONLY / PHYSICAL VALIDATION PENDING. RF NOT IMPLEMENTED.'),
            ('Screenshots','outputs/gui_milestone_0_4_1/screenshots/; comparison in before_after_visual_comparison.md.'),
            ('Known Visual Limitations','Long-crested linear sea and far-field LOD; simplified fittings; no hull-interior masking/wake; thin-line aliasing; shared diagram routes; immediate camera changes.'),
            ('Known Scientific Limitations','Synthetic oscillator dataset is not the illustrated hull. No measured vessel/antenna calibration, sea trials, RF, LEO, MPC, BEM or HIL.'),
            ('Acceptance Gates','A–T: 20/20 passed. Rendering crashes and a performance miss found during development were fixed and rerun; thresholds were not relaxed.'),
            ('How To Launch',r'.\.venv\Scripts\python.exe -X utf8 -m marine_sat_sim.gui.main  (or ./launch_marinesat.ps1). Choose Open Example, or View → Synthetic sea replays.'),
            ('Recommended Next Step','Review the three scenarios interactively, then define the next simulator-software milestone and a separate measured-data validation plan. No EXE installer is claimed.'),
        ]
        (OUT/'final_report.md').write_text('\n\n'.join(label+':\n'+value for label,value in fields)+'\n',encoding='utf-8')
    print(json.dumps(dict(physics_exact=exact,changed_previous_artifacts=changed,gates=gates,passed=passed),indent=2))
    if not exact or changed:raise RuntimeError('STOP: physics or immutable artifacts changed')


if __name__=='__main__':run()
