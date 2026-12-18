"""Space lighting and satellite stills. Does not overwrite earlier review folders."""
import json
import shutil
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'examples'))
import final_presentation_capture as cap

from marine_sat_sim.visualization.satellite_runtime import FOCUS_MODE

OUT = ROOT / 'outputs' / 'space_visual_final_polish_20260924'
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
    report = dict(runtime_mode=plan['mode'], not_to_scale=True)
    try:
        cap.wait_connect(bridge, owned)
        print('CONNECTED', owned.pid, flush=True)
        geo = payloads['geo_overview']
        leo = payloads['leo_overview']
        members = (payloads.get('constellation') or {}).get('satellite', {}).get('members')
        if members and 'satellite' in leo:
            leo['satellite']['members'] = members
        def wanted(name):
            return not selected or name in selected
        if wanted('01_GEO_EARTH_OVERVIEW'):
            cap.send_ready_message(bridge, geo, '01_GEO_EARTH_OVERVIEW', 'EARTH_ORBIT_OVERVIEW')
        if wanted('02_GEO_SATELLITE_FOCUS'):
            cap.send_ready_message(bridge, geo, '02_GEO_SATELLITE_FOCUS', FOCUS_MODE)
        if wanted('03_GEO_SATELLITE_CLOSE'):
            cap.send_ready_message(bridge, geo, '03_GEO_SATELLITE_CLOSE', FOCUS_MODE)
        if wanted('04_LEO_EARTH_OVERVIEW'):
            cap.send_ready_message(bridge, leo, '04_LEO_EARTH_OVERVIEW', 'EARTH_ORBIT_OVERVIEW')
        if wanted('05_SPACE_SYSTEM_OVERVIEW'):
            cap.send_ready_message(bridge, geo, '05_SPACE_SYSTEM_OVERVIEW', 'EARTH_ORBIT_OVERVIEW')
        if wanted('06_MARINESAT_RUNNING'):
            cap.grab_main_window(owned)
        grabbed = OUT / '07_FINAL_MARINESAT_RUNNING.png'
        if grabbed.is_file():
            grabbed.replace(OUT / '06_MARINESAT_RUNNING.png')
        report['pid'] = owned.pid
    finally:
        bridge.close()
        owned.stop()
        deadline = cap.time.monotonic() + 25
        while owned.alive() and cap.time.monotonic() < deadline:
            cap.time.sleep(0.5)
    second = cap.start_owned(plan)
    second_bridge = cap.UnrealStateBridge()
    try:
        cap.wait_connect(second_bridge, second)
        report['second_pid'] = second.pid
        report['second_run_without_manual_cleanup'] = second.pid != report.get('pid')
    finally:
        second_bridge.close()
        second.stop()
    report['status'] = 'EXTERNAL_REVIEW_REQUIRED'
    (OUT / 'space_visual_final_polish.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(dict(pid=report.get('pid'), second_pid=report.get('second_pid'), status=report['status'])), flush=True)


if __name__ == '__main__':
    main()
