"""EngineeringAudioManager: the single owner of all presentation audio playback.

One fixed QSoundEffect per bank entry is created once and reused, so a second run
can never duplicate a loop. Loops are faded toward event/state-derived targets by
one 30 Hz smoother; one-shots fire only on discrete events. A bounded journal
records every cue with the presentation state that produced it (sequence time,
step, simulation time) for synchronization QA. PRESENTATION AUDIO ONLY.
"""
from __future__ import annotations
import json
import time
from collections import deque
from pathlib import Path

from PySide6.QtCore import QObject, QTimer, QUrl

from marine_sat_sim.application.engineering_audio import (
    LOOPS, ONE_SHOT, CATEGORY, ServiceAudioTracker, LockAudioTracker, engineering_settings, gain, telemetry_targets)

AUDIO_DIR = Path(__file__).with_name('assets')/'audio'
# (fade-in, fade-out) seconds per loop family: a driver spins up/down in tens of
# milliseconds, servos ease, ambience breathes in/out slowly.
RELEASE_IDLE_S = .4  # pause/stop: loops release within ~0.4 s
FADES = {'fastener': (.035, .07), 'component': (.25, .35), 'servo': (.25, .5), 'ambience': (1.2, 1.5)}


def _finite_time(row):
    try:
        return float(row.get('time_s'))
    except (TypeError, ValueError, AttributeError):
        return 0.


class EngineeringAudioManager(QObject):
    def __init__(self, parent=None, folder=AUDIO_DIR, enable_playback=True):
        super().__init__(parent)
        self.folder = Path(folder); self.settings = engineering_settings({})
        self.effects = {}; self.backend_error = None; self.available = False
        self.levels = {name: 0. for name in LOOPS}; self.targets = {name: 0. for name in LOOPS}
        self.service = ServiceAudioTracker(); self.lock = LockAudioTracker()
        self.journal = deque(maxlen=4000); self.state = 'READY'; self.telemetry_active = False
        self.service_active = False; self.closed = False; self._last_tick = time.monotonic()
        self.previous_row = None   # preceding telemetry row: finite-difference axis-rate fallback
        self.timer = QTimer(self); self.timer.setInterval(33); self.timer.timeout.connect(self._tick)
        if enable_playback:
            self._load()
        self.timer.start()

    # ------------------------------------------------------------ backend
    def _load(self):
        try:
            from PySide6.QtMultimedia import QSoundEffect
            manifest = json.loads((self.folder/'manifest.json').read_text(encoding='utf-8'))
            for name, info in manifest['files'].items():
                effect = QSoundEffect(self)
                effect.setSource(QUrl.fromLocalFile(str(self.folder/info['file'])))
                effect.setLoopCount(QSoundEffect.Loop.Infinite.value if info['loop'] else 1)
                effect.setVolume(0.)
                self.effects[name] = effect
            self.available = True
        except Exception as exc:  # audio is optional presentation; never block the GUI
            self.effects = {}; self.backend_error = str(exc); self.available = False

    def status(self):
        try:
            from PySide6.QtMultimedia import QSoundEffect
            ready = {n: e.status() == QSoundEffect.Status.Ready for n, e in self.effects.items()}
        except Exception:
            ready = {}
        return dict(available=self.available, error=self.backend_error, ready=ready,
                    playing=sorted(n for n, e in self.effects.items() if e.isPlaying()),
                    levels={k: round(v, 4) for k, v in self.levels.items()}, state=self.state)

    def _log(self, event, **context):
        self.journal.append(dict(t=time.monotonic(), event=event, **context))

    def _fire(self, sound, **context):
        level = gain(self.settings, sound)
        self._log('PLAY', sound=sound, gain=round(level, 4), **context)
        effect = self.effects.get(sound)
        if effect is not None and level > 0:
            effect.setVolume(level); effect.play()

    # ------------------------------------------------------------ settings
    def apply_settings(self, display):
        self.settings = engineering_settings(display); self._log('SETTINGS', mute=self.settings.get('mute'))
        self._retarget()

    # ------------------------------------------------------------ installation
    def service_frame(self, frame, context=None):
        """Called with every installation presentation frame (same frame the renderer uses)."""
        if self.closed:
            return
        self.service_active = frame is not None
        events, loops = self.service.update(frame)
        ctx = dict(context or {})
        if frame is not None:
            ctx.update(step=frame.get('step'), phase=frame.get('phase'))
        for name, data in events:
            self._log(name, **ctx, **data)
            sound = ONE_SHOT.get(name)
            if sound:
                self._fire(sound, **ctx, **data)
        for loop in ('fastener_tool_run', 'fastener_tool_torque'):
            self.targets[loop] = gain(self.settings, loop) if loops['tool'] == loop else 0.
        self.targets['component_slide'] = gain(self.settings, 'component_slide') if loops['slide'] else 0.
        self._tick(force=frame is None)

    def service_paused(self, paused):
        if paused:
            for loop in ('fastener_tool_run', 'fastener_tool_torque', 'component_slide'):
                self.targets[loop] = 0.
            self._log('SERVICE_PAUSED')
        else:
            self._log('SERVICE_RESUMED')

    def service_end(self, outcome):
        """Commit, skip, cancel or failure: every service loop stops, trackers reset."""
        self._log('SERVICE_END', outcome=outcome)
        self.service.reset(); self.service_active = False
        for loop in ('fastener_tool_run', 'fastener_tool_torque', 'component_slide'):
            self.targets[loop] = 0.; self.levels[loop] = 0.; self._apply(loop)

    # ------------------------------------------------------------ telemetry / lifecycle
    def telemetry(self, row, active, tracking=None, hs_m=None, gear_ratios=None):
        """Live or replay row. ``active`` = RUNNING or replay playing. ``hs_m`` / ``gear_ratios`` come from
        the run metadata configuration (main._apply_audio); rows carry neither."""
        if self.closed:
            return
        was = self.telemetry_active; self.telemetry_active = bool(active)
        if active != was:
            self._log('TELEMETRY_ACTIVE' if active else 'TELEMETRY_IDLE')
        previous = self.previous_row
        if row is None or previous is not None and _finite_time(row) < _finite_time(previous):
            previous = None   # replay seek backwards / reset: no finite difference across the jump
        for name, value in telemetry_targets(row, self.settings, active, previous, hs_m, gear_ratios).items():
            self.targets[name] = value
        self.previous_row = row
        moving = {axis: self.targets[f'servo_{axis}_low']+self.targets[f'servo_{axis}_high'] > 0 for axis in ('az', 'el')}
        for axis, now in moving.items():
            key = f'_{axis}_moving'
            if getattr(self, key, False) != now:
                setattr(self, key, now)
                self._log(f'{axis.upper()}_MOVING' if now else f'{axis.upper()}_STOPPED',
                          time_s=(row or {}).get('time_s'))
        if active and tracking is not None:
            for name, data in self.lock.update(tracking, (row or {}).get('time_s')):
                self._log(name, **data); self._fire(ONE_SHOT[name], **data)

    def lifecycle(self, state):
        """READY/RUNNING/PAUSED/STOPPING/COMPLETED/STOPPED/ERROR or REPLAY_* states."""
        if state == self.state:
            return
        self._log('LIFECYCLE', state=state, previous=self.state); self.state = state
        if state not in ('RUNNING', 'REPLAY_PLAYING'):
            self.telemetry(None, False)
        if state in ('READY', 'STOPPED', 'COMPLETED', 'ERROR'):
            self.lock.reset()
            if state == 'READY':
                for name in LOOPS:
                    if not self.service_active or not name.startswith(('fastener', 'component')):
                        self.targets[name] = 0.; self.levels[name] = 0.; self._apply(name)

    def shutdown(self):
        """Application close: stop every effect and release the backend."""
        if self.closed:
            return
        self._log('SHUTDOWN'); self.closed = True; self.timer.stop()
        for name, effect in self.effects.items():
            try:
                effect.stop(); effect.setVolume(0.)
            except RuntimeError:
                pass
        self.levels = {name: 0. for name in LOOPS}

    # ------------------------------------------------------------ mixer
    def _retarget(self):
        for loop in ('fastener_tool_run', 'fastener_tool_torque', 'component_slide'):
            if self.targets[loop] > 0: self.targets[loop] = gain(self.settings, loop)

    def _apply(self, name):
        effect = self.effects.get(name)
        if effect is None:
            return
        value = self.levels[name]
        if value <= 1e-4:
            if effect.isPlaying():
                effect.stop(); self._log('LOOP_STOP', sound=name)
            effect.setVolume(0.)
            return
        effect.setVolume(value)
        if not effect.isPlaying():
            effect.play(); self._log('LOOP_START', sound=name)

    def _tick(self, force=False):
        """Linear ramps toward targets; release is quicker when the simulation is not running."""
        now = time.monotonic(); dt = max(0., min(.25, now-self._last_tick)); self._last_tick = now
        if self.closed:
            return
        idle = self.state not in ('RUNNING', 'REPLAY_PLAYING')
        for name in LOOPS:
            target = self.targets[name]; value = self.levels[name]
            fade_in, fade_out = FADES[name.split('_')[0]]
            if idle and not name.startswith(('fastener', 'component')):
                fade_out = min(fade_out, RELEASE_IDLE_S)
            nominal = max(gain(self.settings, name), 1e-3)
            if force and target == 0. and name.startswith(('fastener', 'component')):
                value = 0.
            elif target > value:
                value = min(target, value+dt*nominal/fade_in)
            elif target < value:
                value = max(target, value-dt*nominal/fade_out)
            self.levels[name] = value
            self._apply(name)
