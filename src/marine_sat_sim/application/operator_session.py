"""Operator workflow around the existing scientific runner.

This is not a second physics engine. It records visualization lifecycle only.
Scientific pause, resume, and stop stay on SimulationController.
"""
from __future__ import annotations

ENGINEERING = 'ENGINEERING'
HIGH_FIDELITY_UNREAL = 'HIGH_FIDELITY_UNREAL'
BACKENDS = (ENGINEERING, HIGH_FIDELITY_UNREAL)

IDLE = 'IDLE'
PREPARING = 'PREPARING'
STARTING_VISUALIZER = 'STARTING_VISUALIZER'
CONNECTING = 'CONNECTING'
RUNNING = 'RUNNING'
PAUSED = 'PAUSED'
STOPPING = 'STOPPING'
STOPPED = 'STOPPED'
ERROR = 'ERROR'

VIEWS = {
    'MARITIME': dict(space_view_mode='LOCAL_MARITIME_SKY', unreal_camera='FOLLOW_VESSEL', overlays=False),
    'ANTENNA': dict(space_view_mode='LOCAL_MARITIME_SKY', unreal_camera='ANTENNA_CLOSEUP', overlays=False),
    'EARTH_ORBIT': dict(space_view_mode='EARTH_ORBIT_OVERVIEW', unreal_camera='EARTH_OVERVIEW', overlays=True),
    'ENGINEERING': dict(space_view_mode='LOCAL_MARITIME_SKY', unreal_camera='ANTENNA_ENGINEERING', overlays=True),
    'FREE': dict(space_view_mode='LOCAL_MARITIME_SKY', unreal_camera='FREE', overlays=False),
    'BOW': dict(space_view_mode='LOCAL_MARITIME_SKY', unreal_camera='BOW', overlays=False),
    'STERN': dict(space_view_mode='LOCAL_MARITIME_SKY', unreal_camera='STERN', overlays=False),
}

FAILURE_CHOICES = ('RETRY', 'ENGINEERING', 'STOP')


class SessionError(ValueError):
    pass


class OperatorSession:
    """Explicit start/pause/stop gate. Science is not stored here."""

    def __init__(self):
        self.state = IDLE
        self.backend = ENGINEERING
        self.runtime_mode = 'DEVELOPMENT'
        self.owned_pid = None
        self.owns_process = False
        self.last_error = None
        self.science_intact = True
        self.view = 'MARITIME'
        self.log: list[str] = []
        self._note('session created')

    def _note(self, text):
        self.log.append(text)

    def select_backend(self, backend):
        if self.state not in (IDLE, STOPPED, ERROR):
            raise SessionError('Visualization backend cannot change while a session is active')
        if backend not in BACKENDS:
            raise SessionError('Unknown visualization backend')
        self.backend = backend
        self._note('backend ' + backend)
        return backend

    def set_view(self, view):
        if view not in VIEWS:
            raise SessionError('Unknown operator view')
        self.view = view
        self._note('view ' + view)
        return dict(VIEWS[view])

    def begin(self):
        if self.state not in (IDLE, STOPPED, ERROR):
            raise SessionError('START disabled while ' + self.state)
        self.last_error = None
        self.science_intact = True
        self.state = PREPARING
        self._note('preparing')
        if self.backend == ENGINEERING:
            self.state = RUNNING
            self._note('engineering running')
            return 'RUN_SCIENCE'
        self.state = STARTING_VISUALIZER
        self._note('starting visualizer')
        return 'LAUNCH'

    def visualizer_launched(self, pid, runtime_mode='DEVELOPMENT', owned=True):
        if self.state != STARTING_VISUALIZER:
            raise SessionError('Launch completion requires STARTING_VISUALIZER')
        self.owned_pid = int(pid)
        self.owns_process = bool(owned)
        self.runtime_mode = runtime_mode
        self.state = CONNECTING
        self._note(f'connecting pid {pid} mode {runtime_mode}')

    def visualizer_failed(self, message):
        self.state = ERROR
        self.last_error = str(message)
        self.science_intact = True
        self._note('visualizer failed: ' + self.last_error)

    def connected(self):
        if self.state != CONNECTING:
            raise SessionError('Connect requires CONNECTING')
        self.state = RUNNING
        self._note('live')

    def timeout(self):
        self.visualizer_failed('Visualization failed.')

    def choose(self, choice):
        if self.state != ERROR:
            raise SessionError('Recovery choice requires ERROR')
        if choice not in FAILURE_CHOICES:
            raise SessionError('Unknown recovery choice')
        self._note('choice ' + choice)
        if choice == 'RETRY':
            self.state = IDLE
            return self.begin()
        if choice == 'ENGINEERING':
            self.backend = ENGINEERING
            self.owned_pid = None
            self.owns_process = False
            self.state = RUNNING
            self._note('engineering fallback')
            return 'RUN_SCIENCE'
        self.state = STOPPED
        self.owned_pid = None
        self.owns_process = False
        return 'STOP'

    def pause(self):
        if self.state != RUNNING:
            raise SessionError('PAUSE only valid while RUNNING')
        self.state = PAUSED
        self._note('paused')

    def resume(self):
        if self.state != PAUSED:
            raise SessionError('RESUME only valid while PAUSED')
        self.state = RUNNING
        self._note('resumed')

    def stop(self):
        if self.state in (IDLE, STOPPED):
            self.state = STOPPED
            return None
        self.state = STOPPING
        pid = self.owned_pid if self.owns_process else None
        self._note('stopping')
        self.state = STOPPED
        self.owned_pid = None
        self.owns_process = False
        return pid

    def note_disconnect(self):
        if self.state in (RUNNING, PAUSED, CONNECTING):
            self.state = ERROR
            self.last_error = 'Visualization disconnected.'
            self.science_intact = True
            self._note('disconnected; scientific results retained')

    def status_label(self):
        if self.backend == ENGINEERING and self.state == RUNNING:
            return 'ENGINEERING'
        return {
            IDLE: 'OFFLINE',
            PREPARING: 'STARTING...',
            STARTING_VISUALIZER: 'STARTING...',
            CONNECTING: 'CONNECTING...',
            RUNNING: 'LIVE',
            PAUSED: 'PAUSED',
            STOPPING: 'STOPPING',
            STOPPED: 'OFFLINE',
            ERROR: 'ERROR',
        }[self.state]
