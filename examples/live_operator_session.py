"""Live high-fidelity session. MarineSat launches Unreal; science stays in Python."""
import json
import os
import time
from pathlib import Path

from marine_sat_sim.application.live_visual_state import enrich
from marine_sat_sim.application.operator_session import OperatorSession, VIEWS
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.render_scene_state import from_simulation_row
from marine_sat_sim.application.satellite_visual_selection import set_mode
from marine_sat_sim.visualization.unreal_bridge import UnrealStateBridge
from marine_sat_sim.visualization.unreal_launcher import launch_plan, start_owned

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / 'outputs' / 'full_application_integration_20260923'


def row(t, az, el):
    return dict(
        time_s=t, antenna_azimuth_rad=az, antenna_elevation_rad=el,
        target_azimuth_rad=0.4, target_elevation_rad=0.8,
        vessel_surge_m=2.0 + 0.1 * t, vessel_sway_m=0.2, vessel_heave_m=0.05,
        vessel_roll_rad=0.02, vessel_pitch_rad=-0.01, vessel_yaw_rad=0.1,
        vessel_u_m_s=3.0, pointing_error_rad=0.00881740972910693, satellite_visible=True)


def payload(project, sample, view, shot=None):
    spec = VIEWS[view]
    set_mode(project, spec['space_view_mode'])
    state = from_simulation_row(sample)
    state['camera'] = spec['unreal_camera']
    state['overlays'] = spec['overlays']
    state['radome_visible'] = view != 'ENGINEERING'
    state = enrich(project, state, sample)
    meta = dict(paused=False, simulation_authoritative=True, capture_dir=str(OUT))
    if shot:
        meta['review_shot'] = shot
    return state, meta


def wait_connect(bridge, process, seconds=180):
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


def run_once(tag):
    os.environ['MARINESAT_LIVE_CAPTURE'] = str(OUT)
    project = new_project()
    session = OperatorSession()
    session.select_backend('HIGH_FIDELITY_UNREAL')
    assert session.begin() == 'LAUNCH'
    plan = launch_plan(ROOT, 'WINDOWED')
    owned = start_owned(plan)
    session.visualizer_launched(owned.pid, plan['mode'])
    bridge = UnrealStateBridge()
    try:
        wait_connect(bridge, owned)
        session.connected()
        samples = [row(0.2, 0.30, 0.70), row(0.4, 0.55, 0.72), row(0.6, 0.90, 0.74)]
        shots = [
            ('MARITIME', '02_LIVE_MARITIME_VIEW'),
            ('ANTENNA', '03_LIVE_ANTENNA_VIEW'),
            ('EARTH_ORBIT', '04_LIVE_EARTH_ORBIT_VIEW'),
            ('ENGINEERING', '05_ENGINEERING_TELEMETRY'),
        ]
        if tag in ('first', 'capture'):
            staging = Path(r'D:\MarineSat_Unreal\Cache\Temp\live_review')
            for _, shot_name in shots:
                for folder in (OUT, staging):
                    existing = folder / f'{shot_name}.png'
                    if existing.is_file():
                        existing.unlink()
        for view, shot in shots:
            state, meta = payload(project, samples[-1], view, shot if tag == 'first' or tag == 'capture' else None)
            bridge.send_state(state, **meta)
            if tag in ('first', 'capture') and shot:
                deadline = time.monotonic() + 45
                while not (OUT / f'{shot}.png').is_file() and time.monotonic() < deadline:
                    time.sleep(0.5)
        session.pause()
        frozen, meta = payload(project, samples[-1], 'MARITIME')
        meta['paused'] = True
        first = bridge.send_state(frozen, **meta)
        second = bridge.send_state(frozen, **meta)
        assert first['simulation_time_s'] == second['simulation_time_s']
        session.resume()
        moved, meta = payload(project, row(0.8, 1.1, 0.76), 'MARITIME')
        bridge.send_state(moved, **meta)
        assert moved['simulation_time_s'] == 0.8
    finally:
        bridge.close()
        pid = session.stop()
        if owned.owned:
            owned.stop()
        deadline = time.monotonic() + 20
        while owned.alive() and time.monotonic() < deadline:
            time.sleep(0.5)
    return dict(tag=tag, pid=pid, mode=plan['mode'], science_intact=session.science_intact, state=session.state)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    report = dict(runs=[run_once('first')])
    report['runs'].append(run_once('second'))
    report['status'] = 'EXTERNAL_REVIEW_REQUIRED'
    (OUT / 'live_session.json').write_text(json.dumps(report, indent=2), encoding='utf-8')
    print(json.dumps(report, indent=2))


if __name__ == '__main__':
    main()
