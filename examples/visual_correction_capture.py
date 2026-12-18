"""Runtime visual correction captures. V3 is selected through the real bridge path."""
from __future__ import annotations

import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / 'src'))
sys.path.insert(0, str(ROOT / 'examples'))

from PySide6.QtWidgets import QApplication

from marine_sat_sim.application.live_visual_state import enrich
from marine_sat_sim.application.operator_session import VIEWS
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.satellite_visual_selection import set_mode
from marine_sat_sim.application.vessel_visual_selection import project_render_state, set_visual
from marine_sat_sim.visualization.unreal_bridge import UnrealStateBridge, encode_message
from marine_sat_sim.visualization.unreal_launcher import launch_plan, start_owned
from marine_sat_sim.visualization.vessel_runtime import IDS
from satellite_review_state import build_payloads

OUT = ROOT / 'outputs' / 'runtime_visual_correction_20260923'
PROBE = Path(r'D:\MarineSat_Unreal\Cache\Temp\mount_probe.json')


def free_gb(drive):
    return shutil.disk_usage(drive + ':/').free / (1024 ** 3)


def row_for(position, attitude_deg, azimuth, elevation):
    roll, pitch, yaw = (value * 3.141592653589793 / 180.0 for value in attitude_deg)
    return dict(
        time_s=12.0,
        vessel_surge_m=position[0], vessel_sway_m=position[1], vessel_heave_m=position[2],
        vessel_roll_rad=roll, vessel_pitch_rad=pitch, vessel_yaw_rad=yaw,
        antenna_azimuth_rad=azimuth, antenna_elevation_rad=elevation,
        target_azimuth_rad=0.50, target_elevation_rad=0.55,
        pointing_error_rad=0.00881740972910693, satellite_visible=True,
        vessel_u_m_s=3.0, vessel_v_m_s=0.0, vessel_w_m_s=0.0,
    )


def presentation(project, sample, view, radome):
    spec = VIEWS[view]
    set_mode(project, spec['space_view_mode'])
    state = project_render_state(project, sample)
    state['camera'] = spec['unreal_camera']
    state['overlays'] = spec['overlays']
    state['radome_visible'] = radome
    return enrich(project, state, sample)


def wait_file(path, timeout):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        if path.is_file() and path.stat().st_size > 20:
            return True
        time.sleep(0.4)
    return False


def wait_connect(bridge, process, seconds=420):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        if not process.alive():
            raise RuntimeError('Visualization process exited before connect')
        try:
            bridge.connect(timeout_s=0.4)
            return
        except OSError:
            time.sleep(1.0)
    raise TimeoutError('Visualization failed.')


def probe(bridge, state, label):
    if PROBE.exists():
        PROBE.unlink()
    bridge.send_state(state, probe=label, simulation_authoritative=True)
    if not wait_file(PROBE, 30):
        raise TimeoutError('mount probe was not written for ' + label)
    return json.loads(PROBE.read_text(encoding='utf-8'))


def send_capture(bridge, state, shot):
    destination = OUT / (shot + '.png')
    staging = Path(r'D:\MarineSat_Unreal\Cache\Temp\live_review') / (shot + '.png')
    for path in (destination, staging):
        if path.exists():
            path.unlink()
    bridge.send_state(state, review_shot=shot, capture_dir=str(OUT), simulation_authoritative=True)
    if not wait_file(destination, 50):
        raise TimeoutError(shot + ' was not written')
    print('CAPTURED', shot, flush=True)


def send_ready_message(bridge, message, shot):
    message = json.loads(json.dumps(message))
    message['sequence'] = bridge.sequence
    bridge.sequence += 1
    message.setdefault('metadata', {})
    message['metadata']['review_shot'] = shot
    message['metadata']['capture_dir'] = str(OUT)
    message['scene']['visual_vessel_asset_id'] = IDS[2]
    destination = OUT / (shot + '.png')
    staging = Path(r'D:\MarineSat_Unreal\Cache\Temp\live_review') / (shot + '.png')
    for path in (destination, staging):
        if path.exists():
            path.unlink()
    bridge._sock.sendall(encode_message(message))
    bridge.sent += 1
    if not wait_file(destination, 50):
        raise TimeoutError(shot + ' was not written')
    print('CAPTURED', shot, flush=True)


def grab_main_window(owned):
    code = (
        'import sys\n'
        'sys.path.insert(0, sys.argv[3])\n'
        'from PySide6.QtWidgets import QApplication\n'
        'from marine_sat_sim.gui.main import MainWindow\n'
        'from marine_sat_sim.visualization.vessel_runtime import IDS\n'
        'from marine_sat_sim.application.vessel_visual_selection import set_visual\n'
        'app = QApplication([])\n'
        'window = MainWindow()\n'
        'window.resize(1600, 900)\n'
        'set_visual(window.project, IDS[2])\n'
        'window.visualization.setCurrentIndex(1)\n'
        'window.session.begin()\n'
        'window.session.visualizer_launched(int(sys.argv[1]), "DEVELOPMENT")\n'
        'window.session.connected()\n'
        'window._sync_visual_status()\n'
        'window.show()\n'
        'app.processEvents()\n'
        'window.grab().save(sys.argv[2])\n'
        'window.close()\n'
    )
    try:
        subprocess.run(
            [sys.executable, '-c', code, str(owned.pid), str(OUT / '06_MARINESAT_V3_RUNNING.png'), str(ROOT / 'src')],
            cwd=str(ROOT), timeout=40, check=False,
        )
    except subprocess.TimeoutExpired:
        print('GUI_GRAB_TIMEOUT', flush=True)


def main():
    if free_gb('C') < 1.0 or free_gb('D') < 20.0:
        raise SystemExit('Refusing launch: C needs 1 GiB free and D needs 20 GiB free.')
    running = subprocess.run(['tasklist', '/FI', 'IMAGENAME eq UnrealEditor.exe'], capture_output=True, text=True)
    if 'UnrealEditor.exe' in running.stdout:
        raise SystemExit('UnrealEditor is already running. Close the existing editor before this capture.')
    OUT.mkdir(parents=True, exist_ok=True)
    for path in OUT.glob('*.png'):
        path.unlink()
    print('BUILD_PAYLOADS', flush=True)
    payloads = build_payloads()
    print('LAUNCH', flush=True)
    plan = launch_plan(ROOT, 'WINDOWED')
    owned = start_owned(plan)
    bridge = UnrealStateBridge()
    project = new_project()
    report = dict(science_solver='python', unreal_role='visualization_client', runtime_mode=plan['mode'])
    try:
        wait_connect(bridge, owned)
        print('CONNECTED', owned.pid, flush=True)
        probes = {}
        for label, asset in (('V1', IDS[0]), ('V2', IDS[1]), ('V3', IDS[2])):
            set_visual(project, asset)
            sample = row_for((40.0, 12.0, -1.0), (2.0, 15.0, -1.0), 0.2, 0.1)
            probes[label] = probe(bridge, presentation(project, sample, 'MARITIME', True), label)
        cases = {
            'zero_zero': ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.0, 0.0),
            'zero_articulated': ((0.0, 0.0, 0.0), (0.0, 0.0, 0.0), 0.40, 0.25),
            'posed_zero': ((80.0, 40.0, -2.0), (4.0, 25.0, -3.0), 0.0, 0.0),
            'posed_articulated': ((80.0, 40.0, -2.0), (4.0, 25.0, -3.0), 0.40, 0.25),
        }
        transforms = {}
        set_visual(project, IDS[2])
        for name, spec in cases.items():
            sample = row_for(*spec)
            state = presentation(project, sample, 'MARITIME', True)
            found = probe(bridge, state, name)
            transforms[name] = dict(
                requested_position_m=list(spec[0]),
                requested_attitude_deg=list(spec[1]),
                requested_az_el_rad=[spec[2], spec[3]],
                scene_vessel_ned_m=state['vessel_position_ned'],
                scene_orientation_rad=state['vessel_orientation_rad'],
                probe=found,
            )
        sample = row_for((40.0, 12.0, -1.0), (2.0, 18.0, -1.0), 0.15, 0.08)
        send_capture(bridge, presentation(project, sample, 'MARITIME', True), '01_V3_LIVE_MARITIME')
        send_capture(bridge, presentation(project, sample, 'ANTENNA', True), '02_V3_ANTENNA_EXTERNAL')
        send_capture(bridge, presentation(project, sample, 'ENGINEERING', False), '03_V3_ANTENNA_ENGINEERING')
        send_ready_message(bridge, payloads['geo_overview'], '04_GEO_EARTH_OVERVIEW_FIXED')
        leo = payloads['leo_overview']
        members = (payloads.get('constellation') or {}).get('satellite', {}).get('members')
        if members and 'satellite' in leo:
            leo['satellite']['members'] = members
        send_ready_message(bridge, leo, '05_LEO_EARTH_OVERVIEW_FIXED')
        grab_main_window(owned)
        paused = presentation(project, sample, 'MARITIME', True)
        first = bridge.send_state(paused, paused=True, simulation_authoritative=True)
        second = bridge.send_state(paused, paused=True, simulation_authoritative=True)
        continued = row_for((48.0, 14.0, -1.0), (2.0, 18.0, -1.0), 0.22, 0.10)
        continued['time_s'] = 13.6
        resumed = presentation(project, continued, 'MARITIME', True)
        moved = bridge.send_state(resumed, paused=False, simulation_authoritative=True)
        report.update(
            pid=owned.pid,
            probes=probes,
            transforms=transforms,
            pause_time_s=[first['simulation_time_s'], second['simulation_time_s']],
            resume_time_s=moved['simulation_time_s'],
            shots=[
                '01_V3_LIVE_MARITIME.png', '02_V3_ANTENNA_EXTERNAL.png',
                '03_V3_ANTENNA_ENGINEERING.png', '04_GEO_EARTH_OVERVIEW_FIXED.png',
                '05_LEO_EARTH_OVERVIEW_FIXED.png', '06_MARINESAT_V3_RUNNING.png',
            ],
        )
    finally:
        bridge.close()
        owned.stop()
        deadline = time.monotonic() + 25
        while owned.alive() and time.monotonic() < deadline:
            time.sleep(0.5)
    second_owned = start_owned(plan)
    second_bridge = UnrealStateBridge()
    try:
        wait_connect(second_bridge, second_owned)
        report['second_pid'] = second_owned.pid
        report['second_run_without_manual_cleanup'] = second_owned.pid != report.get('pid')
    finally:
        second_bridge.close()
        second_owned.stop()
    report['status'] = 'EXTERNAL_REVIEW_REQUIRED'
    (OUT / 'visual_correction.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps({key: report.get(key) for key in ('pid', 'second_pid', 'shots', 'status')}, indent=2))


if __name__ == '__main__':
    main()
