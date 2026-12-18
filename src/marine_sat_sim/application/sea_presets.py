"""Sea-state presets derived from the existing JONSWAP input limits. No new sea model.

Audit of the existing inputs (project ocean component, schema in application/project.py):
hs_m 0..4 m (editable), tp_s 2..20 s, gamma 1..7, bins, seed, omega range; the wave
direction is fixed at 0 in the editor (experiment override scenario.heading_rad exists).
Presets only choose values inside those bounds; HIGHEST is the schema maximum Hs = 4 m.
Vessel response comes solely from the existing synthetic Cummins oscillator fixture
("Mathematical oscillators — NOT a hull"). No survival, operability or certification claim.
"""
from __future__ import annotations
import math
from dataclasses import dataclass, asdict

G = 9.80665
HS_LIMITS = (0., 4.)
TP_LIMITS = (2., 20.)


@dataclass(frozen=True)
class SeaPreset:
    name: str
    hs_m: float
    tp_s: float
    gamma: float = 3.3
    note: str = ''

    @property
    def peak_wavelength_m(self):
        return G*self.tp_s**2/(2*math.pi)

    @property
    def steepness(self):
        return self.hs_m/self.peak_wavelength_m

    def as_dict(self):
        return dict(asdict(self), peak_wavelength_m=self.peak_wavelength_m, steepness_hs_over_lambda=self.steepness)


PRESETS = {
    'CALM': SeaPreset('CALM', .25, 5., note='Low swell'),
    'MODERATE': SeaPreset('MODERATE', 1., 7., note='Project default sea'),
    'ROUGH': SeaPreset('ROUGH', 2.5, 9., note='Higher, longer waves'),
    'HIGHEST': SeaPreset('HIGHEST', 4., 10., note='HIGHEST SUPPORTED: schema maximum Hs 4 m'),
}
DISCLAIMER = ('SYNTHETIC JONSWAP INPUT · response from synthetic oscillator fixture (not a hull) · '
              'no survival / operability / certification claim')


def validate(hs_m, tp_s):
    if not (HS_LIMITS[0] <= hs_m <= HS_LIMITS[1]):
        raise ValueError(f'Hs must be {HS_LIMITS[0]:g} … {HS_LIMITS[1]:g} m (existing model input range)')
    if not (TP_LIMITS[0] <= tp_s <= TP_LIMITS[1]):
        raise ValueError(f'Tp must be {TP_LIMITS[0]:g} … {TP_LIMITS[1]:g} s (existing model input range)')


def apply_sea_preset(project, name, hs_m=None, tp_s=None):
    """Write a preset (or CUSTOM values) into the project's existing ocean inputs."""
    ocean = next(c for c in project.graph.components if c.type == 'ocean')
    if name == 'CUSTOM':
        hs, tp, gamma = float(hs_m), float(tp_s), float(ocean.parameters.get('gamma', 3.3))
    else:
        preset = PRESETS[name]; hs, tp, gamma = preset.hs_m, preset.tp_s, preset.gamma
    validate(hs, tp)
    ocean.parameters.update(hs_m=hs, tp_s=tp, gamma=gamma)
    return project


def classify(hs_m, tp_s):
    """Name of the matching preset, else CUSTOM."""
    for name, p in PRESETS.items():
        if abs(p.hs_m - hs_m) < 1e-9 and abs(p.tp_s - tp_s) < 1e-9:
            return name
    return 'CUSTOM'
