"""Engineering audio: event/state-driven, synchronized, provenance-tracked. Presentation only."""
import hashlib
import json
import math
import wave
from pathlib import Path
import numpy as np
import pytest
from marine_sat_sim.application.engineering_audio import (
    ServiceAudioTracker, LockAudioTracker, servo_mix, telemetry_targets, engineering_settings, ONE_SHOT, LOOPS)
from marine_sat_sim.application.project import new_project
from marine_sat_sim.experiments.models import scientific_project
from marine_sat_sim.application.audio_presentation import store_settings
from marine_sat_sim.visualization.service_sequence import ServiceSequence

AUDIO = Path(__file__).resolve().parents[1]/'src/marine_sat_sim/gui/assets/audio'


def test_audio_bank_provenance_format_and_hashes():
    manifest = json.loads((AUDIO/'manifest.json').read_text(encoding='utf-8'))
    assert 'PROCEDURALLY GENERATED' in manifest['classification'] and 'No recordings' in manifest['provenance']
    assert set(ONE_SHOT.values()) | set(LOOPS) <= set(manifest['files'])
    for name, info in manifest['files'].items():
        path = AUDIO/info['file']
        assert hashlib.sha256(path.read_bytes()).hexdigest() == info['sha256']
        with wave.open(str(path)) as handle:
            assert (handle.getnchannels(), handle.getsampwidth(), handle.getframerate()) == (1, 2, 48000)
            x = np.frombuffer(handle.readframes(handle.getnframes()), '<i2')/32767
        assert np.max(np.abs(x)) < 10**(-1/20)+1e-4       # never clipped, <= -1 dBFS
        if not info['loop']:
            assert abs(x[-1]) < 1e-3 and abs(x[0]) < 1e-3    # click-free edges
        else:
            step = np.percentile(np.abs(np.diff(x)), 99.9)
            assert abs(x[0]-x[-1]) <= step*1.5               # seamless wrap


def test_generator_reproduces_shipped_bank(tmp_path):
    from marine_sat_sim.application.audio_synthesis import write_bank
    shipped = json.loads((AUDIO/'manifest.json').read_text(encoding='utf-8'))
    regenerated = write_bank(tmp_path)
    assert {k: v['sha256'] for k, v in regenerated['files'].items()} == {k: v['sha256'] for k, v in shipped['files'].items()}


def _events(role='az_motor', dt=1/30):
    sequence = ServiceSequence(role); tracker = ServiceAudioTracker(); events = []; frames = []
    while not sequence.done:
        sequence.advance(dt); frame = sequence.frame(); frames.append((sequence.elapsed, frame))
        for name, data in tracker.update(frame)[0]:
            events.append((sequence.elapsed, name, frame['step'], data))
    events += [(sequence.elapsed, n, 'END', d) for n, d in tracker.update(None)[0]]
    return events, frames


@pytest.mark.parametrize('role', ['az_motor', 'el_motor', 'gearbox', 'encoder', 'imu', 'current_sensor'])
def test_installation_audio_is_event_synchronized(role):
    events, frames = _events(role)
    names = [e[1] for e in events]
    wired = role != 'gearbox'  # the gearbox has no electrical lead: no connector cues at all
    order = (['CONNECTOR_UNLOCK', 'CONNECTOR_DISCONNECT'] if wired else []) + ['FASTENER_RELEASE', 'COMPONENT_MOVING',
             'COMPONENT_SEATED', 'FASTENER_INSERT', 'FASTENER_FINAL_CLICK'] + (['CONNECTOR_RECONNECT'] if wired else []) + ['INSTALL_COMPLETE']
    positions = [names.index(n) for n in order]
    assert positions == sorted(positions)
    count = len(frames[0][1]['bolts'])
    assert names.count('FASTENER_RELEASE') == names.count('FASTENER_INSERT') == names.count('FASTENER_FINAL_CLICK') == count
    assert names.count('FASTENER_ROTATING') == names.count('FASTENER_STOP') == 4*count
    assert names.count('CONNECTOR_RECONNECT') == int(wired) and names.count('COMPONENT_SEATED') == 1
    assert names.count('CONNECTOR_UNLOCK') == names.count('CONNECTOR_DISCONNECT') == int(wired)
    # Every final click coincides with the tick in which that fastener reaches zero turns.
    for t, name, step, data in events:
        if name == 'FASTENER_FINAL_CLICK':
            frame = next(f for time, f in frames if abs(time-t) < 1e-12)
            assert frame['bolts'][data['index']]['turns'] == 0 and step == 'FASTENERS_LOCK'
        if name == 'COMPONENT_SEATED':
            assert step == 'FASTENERS_INSERT'
        if name in ('CONNECTOR_UNLOCK', 'CONNECTOR_DISCONNECT'):
            assert step == name


def test_cancel_and_pause_leave_no_tool_loop():
    sequence = ServiceSequence('az_motor', elapsed=1.05); tracker = ServiceAudioTracker()
    events, loops = tracker.update(sequence.frame())
    assert loops['tool'] == 'fastener_tool_torque'
    events, loops = tracker.update(None)
    assert ('FASTENER_STOP', {}) in events and loops['tool'] is None


def test_servo_mapping_uses_recorded_rates_with_deadband():
    assert servo_mix(0.) == (0., 0.) and servo_mix(.002) == (0., 0.)
    low, high = servo_mix(.02); assert low > high > 0 or high == 0
    low, high = servo_mix(.5); assert high > low
    settings = engineering_settings({})
    row = dict(antenna_azimuth_rate_rad_s=.2, antenna_elevation_rate_rad_s=0., wind_speed_mps=8.)
    active = telemetry_targets(row, settings, True)
    assert active['servo_az_low']+active['servo_az_high'] > 0 and active['servo_el_low'] == active['servo_el_high'] == 0
    assert active['ambience_water'] > 0
    assert all(v == 0 for v in telemetry_targets(row, settings, False).values())
    muted = engineering_settings({'audio_presentation': dict(mute=True)})
    assert all(v == 0 for v in telemetry_targets(row, muted, True).values())


def test_geometric_lock_cues_once_with_debounce():
    tracker = LockAudioTracker()
    unlocked = dict(state='ACQUIRING / OUT OF TOLERANCE', locked=False)
    locked = dict(state='GEOMETRIC POINTING LOCK', locked=True)
    assert tracker.update(unlocked, 0.) == []
    assert tracker.update(locked, 1.) == []          # must persist
    assert tracker.update(unlocked, 1.2) == []       # chatter: no cue
    assert tracker.update(locked, 1.4) == []
    events = tracker.update(locked, 2.0)
    assert [e[0] for e in events] == ['GEOMETRIC_LOCK_ENTER']
    assert tracker.update(locked, 9.) == []           # never repeats while locked
    tracker.update(unlocked, 10.); events = tracker.update(unlocked, 10.6)
    assert [e[0] for e in events] == ['GEOMETRIC_LOCK_LOST']
    # A re-lock inside the cooldown is deferred, never announced twice in a row.
    tracker.update(locked, 11.); tracker.update(locked, 11.7)
    tracker.update(unlocked, 12.); later = tracker.update(unlocked, 14.)
    assert later == []
    sequence = []
    for k, t in enumerate(np.arange(20., 60., .25)):
        state = locked if (k//7) % 2 else unlocked
        sequence += [e[0] for e in tracker.update(state, t)]
    assert all(a != b for a, b in zip(sequence, sequence[1:]))


def test_audio_settings_are_presentation_only():
    project = new_project(); before = scientific_project(project)
    store_settings(project, dict(MASTER=.5, MECHANICAL=.2, ENVIRONMENT=.3, NOTIFICATION=.4, mute=True))
    assert scientific_project(project) == before
    settings = engineering_settings(project.display)
    assert settings['MECHANICAL'] == .2 and settings['NOTIFICATION'] == .4 and settings['mute'] is True


def test_manager_lifecycle_has_no_duplicate_or_stale_loops(monkeypatch):
    monkeypatch.setenv('QT_QPA_PLATFORM', 'offscreen')
    from PySide6.QtWidgets import QApplication
    app = QApplication.instance() or QApplication([])
    from marine_sat_sim.gui.audio_manager import EngineeringAudioManager
    manager = EngineeringAudioManager(enable_playback=False)
    row = dict(time_s=1., antenna_azimuth_rate_rad_s=.3, antenna_elevation_rate_rad_s=.1)
    for run in range(2):
        manager.lifecycle('RUNNING'); manager.telemetry(row, True)
        assert manager.targets['servo_az_high'] > 0 and manager.targets['ambience_water'] > 0
        manager.lifecycle('PAUSED')
        assert all(manager.targets[n] == 0 for n in LOOPS)
        manager.lifecycle('RUNNING'); manager.telemetry(row, True)
        manager.lifecycle('STOPPED'); manager.lifecycle('READY')
        assert all(manager.levels[n] == 0 for n in LOOPS)
    sequence = ServiceSequence('gearbox', elapsed=1.05)
    manager.service_frame(sequence.frame()); assert manager.targets['fastener_tool_torque'] > 0
    manager.service_end('CANCELLED')
    assert manager.levels['fastener_tool_torque'] == 0 and manager.targets['fastener_tool_torque'] == 0
    manager.shutdown(); manager.telemetry(row, True)
    assert manager.closed and all(v == 0 for v in manager.levels.values())
    assert any(e['event'] == 'SHUTDOWN' for e in manager.journal)
