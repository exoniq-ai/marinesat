"""NEXT-7.0 Unreal visualization foundation. Display-only; no physics mutation."""
import json
from pathlib import Path
import numpy as np
from marine_sat_sim.application.project import new_project
from marine_sat_sim.application.renderer import PRODUCTION_BACKEND, create_renderer
from marine_sat_sim.application.render_scene_state import (
    SCHEMA_VERSION, from_simulation_row, to_bridge_message, validate_bridge_message,
    ned_to_unreal_translation, antenna_unreal_degrees, state_fingerprint)
from marine_sat_sim.application.service import build_scenario
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.visualization.unreal_bridge import (
    UnrealStateListener, UnrealStateBridge, decode_message, write_reference_replay,
    replay_to_bridge)


def test_production_renderer_remains_qt_quick_3d():
    assert PRODUCTION_BACKEND == 'qt_quick_3d'
    assert create_renderer().backend_id == 'qt_quick_3d'


def test_bridge_message_units_and_actual_plant_angles():
    p = new_project(); p.duration_s = 0.02
    row = SimulationEngine(0.002, 0.02).run(build_scenario(p))[-1]
    saved = dict(row)
    state = from_simulation_row(row)
    message = to_bridge_message(state, sequence=7)
    validate_bridge_message(message)
    assert message['schema_version'] == SCHEMA_VERSION
    assert message['sequence'] == 7
    assert message['units']['angle'] == 'rad'
    assert message['antenna']['drives'] == 'actual_plant'
    assert message['antenna']['azimuth_rad'] == row['antenna_azimuth_rad']
    assert message['antenna']['elevation_rad'] == row['antenna_elevation_rad']
    assert abs(message['antenna']['azimuth_deg'] - np.rad2deg(row['antenna_azimuth_rad'])) < 1e-9
    n, e, d = state['vessel_position_ned']
    assert ned_to_unreal_translation((n, e, d)) == (n, e, -d)
    mapped = antenna_unreal_degrees(row['antenna_azimuth_rad'], row['antenna_elevation_rad'])
    assert mapped['azimuth_rad'] == row['antenna_azimuth_rad']
    assert row == saved


def test_malformed_and_los_cannot_drive_antenna():
    state = from_simulation_row(SimulationEngine(0.002, 0.02).run(build_scenario(new_project()))[-1])
    message = to_bridge_message(state)
    message['antenna']['drives'] = 'required_los'
    try:
        validate_bridge_message(message)
        assert False
    except ValueError as exc:
        assert 'actual plant' in str(exc)
    try:
        decode_message(b'{not-json')
        assert False
    except ValueError as exc:
        assert 'malformed' in str(exc)
    try:
        validate_bridge_message({'schema_version': 99})
        assert False
    except ValueError:
        pass


def test_tcp_bridge_preserves_python_state_and_handles_disconnect():
    listener = UnrealStateListener(port=17991).start()
    try:
        p = new_project(); p.duration_s = 0.02
        rows = SimulationEngine(0.002, 0.02).run(build_scenario(p))
        bridge = UnrealStateBridge(port=17991)
        bridge.connect()
        replay_to_bridge(rows, bridge)
        got = listener.wait_count(len(rows), timeout_s=2.0)
        assert len(got) == len(rows)
        for row, msg in zip(rows, got):
            assert abs(msg['simulation_time_s'] - row['time_s']) < 1e-12
            assert abs(msg['antenna']['azimuth_rad'] - row['antenna_azimuth_rad']) < 1e-12
            assert abs(msg['antenna']['elevation_rad'] - row['antenna_elevation_rad']) < 1e-12
            assert msg['tracking']['pointing_error_rad'] == row['pointing_error_rad']
        bridge.close()
        listener.close()
        orphan = UnrealStateBridge(port=17991)
        state = from_simulation_row(rows[-1])
        orphan.send_state(state)
        assert orphan.connected is False
        assert orphan.dropped == 1
        assert orphan.last_error == 'disconnected'
    finally:
        listener.close()


def test_reference_replay_jsonl_is_deterministic_and_not_science(tmp_path):
    p = new_project(); p.duration_s = 0.02
    before = SimulationEngine(0.002, 0.02).run(build_scenario(p))
    path = tmp_path / 'next70_replay.jsonl'
    info = write_reference_replay(before, path)
    assert info['label'] == 'MARINESAT_REFERENCE_REPLAY'
    lines = path.read_text(encoding='utf-8').splitlines()
    assert len(lines) == len(before)
    first = json.loads(lines[0])
    assert first['metadata']['production_renderer'] == 'qt_quick_3d'
    p.display.update(quality='HIGH')
    after = SimulationEngine(0.002, 0.02).run(build_scenario(p))
    assert after == before
    a = state_fingerprint(from_simulation_row(before[-1]))
    b = state_fingerprint(from_simulation_row(before[-1]))
    assert a == b
