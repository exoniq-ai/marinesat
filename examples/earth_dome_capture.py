"""Earth, dome, and water-contact stills. Does not overwrite earlier review folders."""
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'examples'))
import final_presentation_capture as cap

from marine_sat_sim.visualization.satellite_runtime import FOCUS_MODE

OUT = ROOT / 'outputs' / 'earth_dome_correction_20260924'
cap.OUT = OUT


def main():
    if cap.free_gb('C') < 1.0 or cap.free_gb('D') < 20.0:
        raise SystemExit('Refusing launch: C needs 1 GiB free and D needs 20 GiB free.')
    running = subprocess.run(['tasklist', '/FI', 'IMAGENAME eq UnrealEditor.exe'], capture_output=True, text=True)
    if 'UnrealEditor.exe' in running.stdout:
        raise SystemExit('UnrealEditor is already running.')
    OUT.mkdir(parents=True, exist_ok=True)
    selected = [name.strip() for name in __import__('os').environ.get('MARINESAT_SHOTS', '').split(',') if name.strip()]
    if not selected:
        for path in OUT.glob('*.png'):
            path.unlink()
    print('BUILD_PAYLOADS', flush=True)
    payloads = cap.build_payloads()
    print('LAUNCH', flush=True)
    plan = cap.launch_plan(ROOT, 'WINDOWED')
    owned = cap.start_owned(plan)
    bridge = cap.UnrealStateBridge()
    project = cap.new_project()
    cap.set_visual(project, cap.IDS[2])
    report = dict(runtime_mode=plan['mode'], visual_vessel=cap.IDS[2], not_to_scale=True)
    try:
        cap.wait_connect(bridge, owned)
        print('CONNECTED', owned.pid, flush=True)
        sample = cap.row_for((40.0, 12.0, -1.0), (2.0, 4.0, -6.0), 0.15, 0.08)
        posed = cap.row_for((80.0, 20.0, -1.0), (3.0, 4.0, -8.0), 0.15, 0.08)
        def wanted(name):
            return not selected or name in selected
        if wanted('01_MARITIME_WATER_CONTACT'):
            cap.send_capture(bridge, cap.presentation(project, posed, 'MARITIME', True), '01_MARITIME_WATER_CONTACT')
        if wanted('02_ANTENNA_ENGINEERING_OPEN'):
            cap.send_capture(bridge, cap.presentation(project, sample, 'ENGINEERING', False), '02_ANTENNA_ENGINEERING_OPEN')
        if wanted('03_ANTENNA_RADOME_MODE'):
            cap.send_capture(bridge, cap.presentation(project, sample, 'ANTENNA', True), '03_ANTENNA_RADOME_MODE')
        if wanted('04_EARTH_GEO_OVERVIEW'):
            cap.send_ready_message(bridge, payloads['geo_overview'], '04_EARTH_GEO_OVERVIEW', 'EARTH_ORBIT_OVERVIEW')
        if wanted('05_GEO_SATELLITE_FOCUS'):
            cap.send_ready_message(bridge, payloads['geo_overview'], '05_GEO_SATELLITE_FOCUS', FOCUS_MODE)
        leo = payloads['leo_overview']
        members = (payloads.get('constellation') or {}).get('satellite', {}).get('members')
        if members and 'satellite' in leo:
            leo['satellite']['members'] = members
        if wanted('06_EARTH_LEO_OVERVIEW'):
            cap.send_ready_message(bridge, leo, '06_EARTH_LEO_OVERVIEW', 'EARTH_ORBIT_OVERVIEW')
        if wanted('07_DOME_DIAGNOSTIC_BEFORE'):
            cap.send_capture(bridge, cap.presentation(project, sample, 'ENGINEERING', False), '07_DOME_DIAGNOSTIC_BEFORE')
        if wanted('08_DOME_DIAGNOSTIC_AFTER'):
            cap.send_capture(bridge, cap.presentation(project, sample, 'ENGINEERING', False), '08_DOME_DIAGNOSTIC_AFTER')
        if wanted('09_MARINESAT_RUNNING'):
            cap.grab_main_window(owned)
        grabbed = OUT / '07_FINAL_MARINESAT_RUNNING.png'
        if grabbed.is_file():
            grabbed.replace(OUT / '09_MARINESAT_RUNNING.png')
        paused = cap.presentation(project, sample, 'MARITIME', True)
        first = bridge.send_state(paused, paused=True, simulation_authoritative=True)
        second = bridge.send_state(paused, paused=True, simulation_authoritative=True)
        continued = cap.row_for((48.0, 14.0, -1.0), (2.0, 4.0, -6.0), 0.22, 0.10, time_s=13.6)
        moved = bridge.send_state(cap.presentation(project, continued, 'MARITIME', True), paused=False, simulation_authoritative=True)
        report.update(pid=owned.pid, pause_time_s=[first['simulation_time_s'], second['simulation_time_s']],
                      resume_time_s=moved['simulation_time_s'])
    finally:
        bridge.close()
        owned.stop()
        deadline = cap.time.monotonic() + 25
        while owned.alive() and cap.time.monotonic() < deadline:
            cap.time.sleep(0.5)
    second_owned = cap.start_owned(plan)
    second_bridge = cap.UnrealStateBridge()
    try:
        cap.wait_connect(second_bridge, second_owned)
        report['second_pid'] = second_owned.pid
        report['second_run_without_manual_cleanup'] = second_owned.pid != report.get('pid')
    finally:
        second_bridge.close()
        second_owned.stop()
    probe = Path(r'D:\MarineSat_Unreal\Cache\Temp\dome_ownership.json')
    if probe.is_file():
        shutil.copy2(probe, OUT / 'dome_ownership.json')
    report['status'] = 'EXTERNAL_REVIEW_REQUIRED'
    (OUT / 'earth_dome_correction.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(dict(pid=report.get('pid'), second_pid=report.get('second_pid'), status=report['status'])), flush=True)


if __name__ == '__main__':
    main()
