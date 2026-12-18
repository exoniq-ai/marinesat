"""Renderer-neutral visual descriptor and the Qt pose adapter.

The adapter is the only place that turns a SimulationFrame pose into Qt coordinates.
QML receives the resulting position, quaternion, and local mount. It does not
apply NED signs itself.
"""
from __future__ import annotations
import hashlib
from pathlib import Path
import numpy as np
from pydantic import BaseModel, ConfigDict, Field
from marine_sat_sim.application.scene import P, quaternion
from marine_sat_sim.math.rotations import euler_rotation, Rz, Ry
from marine_sat_sim.visualization.research_vessel_mesh import (
    LEGACY_ID, VISUAL_ID, WATERLINE_Y, mount_local_m, repository_root)

HYDRO_LABEL = 'Synthetic 6DOF oscillator fixture — not this hull'


class Anchor(BaseModel):
    model_config = ConfigDict(extra='forbid')
    id: str
    position_m: tuple[float, float, float]
    note: str = ''


class VisualAssetDescriptor(BaseModel):
    model_config = ConfigDict(extra='forbid')
    visual_asset_id: str
    display_name: str
    source: str
    author: str
    license: str
    attribution: str
    version: str
    content_hash: str
    model_file: str
    length_unit_in_file: str = 'm'
    axis_adapter: str
    scale: float = 1.0
    waterline_offset_m: float
    waterline_note: str
    motion_origin_offset_m: tuple[float, float, float]
    geometry_match_status: str = 'NOT_MATCHED'
    commercial_distribution: str
    anchors: list[Anchor] = Field(default_factory=list)

    def anchor(self, identity: str) -> Anchor:
        found = [item for item in self.anchors if item.id == identity]
        if not found:
            raise KeyError(identity)
        return found[0]


def research_vessel_descriptor(root: Path | None = None) -> VisualAssetDescriptor:
    root = root or repository_root()
    archive = root / 'research-vessel-ii.zip'
    digest = hashlib.sha256(archive.read_bytes()).hexdigest() if archive.is_file() else 'MISSING'
    mount = mount_local_m()
    return VisualAssetDescriptor(
        visual_asset_id=VISUAL_ID,
        display_name='Research Vessel II',
        source='Sketchfab https://skfb.ly/pEr86',
        author='gogiart',
        license='CC BY 4.0',
        attribution='"Research Vessel II" (https://skfb.ly/pEr86) by gogiart is licensed under CC BY 4.0.',
        version='source-zip-2026-09-17',
        content_hash=digest,
        model_file='research-vessel-ii.zip',
        axis_adapter='file Y-up, bow +Z, metres → Qt +X forward, +Y up, +Z starboard; translation seats the estimated waterline and length center on the vessel root',
        waterline_offset_m=WATERLINE_Y,
        waterline_note='Visual estimate from the hull breadth, not a surveyed waterline.',
        motion_origin_offset_m=(0.0, 0.0, 0.0),
        geometry_match_status='NOT_MATCHED',
        commercial_distribution='CC BY 4.0 permits commercial use with the attribution above. No additional local restriction was found. Attribution must travel with the product.',
        anchors=[
            Anchor(id='ANTENNA_MOUNT_01', position_m=mount,
                   note='Authored on a generic visual platform above the wheelhouse centerline, clear of the flanking towers and the stern crane. The platform top is the foundation contact. Not a runtime raycast and not the masthead.'),
            Anchor(id='CAMERA_FOLLOW', position_m=(16.0, 11.0, 20.0),
                   note='World offset from vessel translation. Not rotated by roll, pitch, or yaw.'),
            Anchor(id='CAMERA_BOW', position_m=(26.0, 8.0, 7.0),
                   note='Vessel-local eye ahead of the bow, looking back at the foredeck.'),
            Anchor(id='CAMERA_STERN', position_m=(-18.0, 14.0, -16.0),
                   note='Vessel-local eye above and to port of the stern crane, aimed at the antenna.'),
            Anchor(id='CAMERA_ANTENNA', position_m=(mount[0] + 5.5, mount[1] + 2.8, mount[2] - 4.5),
                   note='Vessel-local eye. Wide enough to show the dish and the nearby deck.'),
            Anchor(id='CAMERA_ENGINEERING', position_m=(22.0, 16.0, 26.0),
                   note='Vessel-local three-quarter overview of the whole vessel.'),
        ],
    )


def save_descriptor(path: Path | None = None) -> Path:
    root = repository_root()
    path = path or root / 'data' / 'assets' / 'visuals' / 'research-vessel-ii' / 'descriptor.json'
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_text(research_vessel_descriptor(root).model_dump_json(indent=2), encoding='utf-8')
    return path


def qt_pose(frame: dict) -> dict:
    """SimulationFrame vessel pose and actual AZ/EL to Qt parent quantities."""
    pose = frame['vessel']['pose']
    north, east, down = pose['position_ned_m']
    roll, pitch, yaw = pose['orientation_rad']
    rotation = euler_rotation(roll, pitch, yaw)
    position = P @ np.array([north, east, down], dtype=float)
    azimuth = float(frame['antenna']['azimuth_rad'])
    elevation = float(frame['antenna']['elevation_rad'])
    return {
        'position': [float(v) for v in position],
        'vessel_rotation': quaternion(P @ rotation @ P.T),
        'az_rotation': quaternion(P @ Rz(azimuth) @ P.T),
        'el_rotation': quaternion(P @ Ry(elevation) @ P.T),
        'azimuth_rad': azimuth,
        'elevation_rad': elevation,
    }


def view_decision(visual_id: str | None, mesh_available: bool) -> dict:
    """Unknown ids do not fall back to another hull."""
    if visual_id == LEGACY_ID:
        return {'use_real_vessel': False, 'legacy_procedural': True, 'watch': 'LEGACY',
                'banner_vessel': 'LEGACY PROCEDURAL VISUAL'}
    if visual_id in (None, '', VISUAL_ID):
        if not mesh_available:
            return {'use_real_vessel': False, 'legacy_procedural': False, 'watch': 'FAIL',
                    'banner_vessel': 'Research Vessel II — MESH MISSING'}
        return {'use_real_vessel': True, 'legacy_procedural': False, 'watch': 'PASS',
                'banner_vessel': 'Research Vessel II'}
    return {'use_real_vessel': False, 'legacy_procedural': False, 'watch': 'FAIL',
            'banner_vessel': f'UNKNOWN VISUAL {visual_id}'}


def identity_banner(decision: dict, hydro: str = HYDRO_LABEL) -> str:
    return (f"VISUAL VESSEL:\n{decision['banner_vessel']}\n"
            f"HYDRODYNAMIC MODEL:\n{hydro}\n"
            'GEOMETRY MATCH:\nNOT MATCHED')
