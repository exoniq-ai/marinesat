"""Renderer adapter. Presentation only. Never owns scientific state.

Production backend remains Qt Quick 3D. Alternate bake-off backends are not
exposed as production defaults.
"""
from __future__ import annotations
from pathlib import Path
from typing import Any
from marine_sat_sim.application.render_scene_state import (
    default_render_scene_state, state_fingerprint)

PRODUCTION_BACKEND = 'qt_quick_3d'
EXPERIMENTAL_BACKENDS: tuple[str, ...] = ()
SUPPORTED_BACKENDS = (PRODUCTION_BACKEND,) + EXPERIMENTAL_BACKENDS


def create_renderer(backend: str = PRODUCTION_BACKEND, viewport=None):
    if backend not in SUPPORTED_BACKENDS:
        raise ValueError(f'unsupported render backend {backend!r}; production is {PRODUCTION_BACKEND}')
    return QtQuick3DRenderer(viewport)


class QtQuick3DRenderer:
    """Thin adapter over the existing Viewport. Physics stays in SimulationEngine."""
    backend_id = PRODUCTION_BACKEND
    status = 'PRODUCTION'

    def __init__(self, viewport=None):
        self.viewport = viewport
        self._state = default_render_scene_state()
        self._assets: dict[str, Any] = {}

    def initialize(self):
        return self.backend_id

    def load_visual_assets(self, assets=None):
        self._assets = dict(assets or {})
        return dict(self._assets)

    def set_scene_state(self, state: dict[str, Any]):
        self._state = dict(state)
        return state_fingerprint(self._state)

    def update_vessel_pose(self, position_ned, orientation_rad):
        self._state['vessel_position_ned'] = tuple(position_ned)
        self._state['vessel_orientation_rad'] = tuple(orientation_rad)
        return state_fingerprint(self._state)

    def update_antenna_pose(self, azimuth_rad, elevation_rad):
        self._state['antenna_azimuth_rad'] = float(azimuth_rad)
        self._state['antenna_elevation_rad'] = float(elevation_rad)
        return state_fingerprint(self._state)

    def update_ocean(self, hs_m, tp_s, heading_rad, seed=None):
        self._state['ocean_hs_m'] = float(hs_m)
        self._state['ocean_tp_s'] = float(tp_s)
        self._state['ocean_heading_rad'] = float(heading_rad)
        if seed is not None:
            self._state['visual_seed'] = int(seed)
        return state_fingerprint(self._state)

    def update_wake(self, speed_m_s):
        self._state['wake_speed_m_s'] = float(speed_m_s)
        return state_fingerprint(self._state)

    def update_overlays(self, enabled: bool):
        self._state['overlays'] = bool(enabled)
        return state_fingerprint(self._state)

    def set_camera(self, name: str):
        self._state['camera'] = str(name)
        if self.viewport is not None:
            self.viewport.set_camera(name)
        return self._state['camera']

    def render(self):
        return state_fingerprint(self._state)

    def capture_frame(self, path: Path):
        path = Path(path)
        path.parent.mkdir(parents=True, exist_ok=True)
        if self.viewport is None:
            return dict(ok=False, bytes=0, error='no viewport')
        image = self.viewport.grabFramebuffer()
        ok = (not image.isNull()) and image.save(str(path))
        return dict(ok=ok, bytes=path.stat().st_size if path.is_file() else 0)

    def shutdown(self):
        self.viewport = None

    def last_state(self):
        return dict(self._state)
