"""Longitudinal gust wrapper over a steady wind (Froya single-point spectrum).

IDENTITY BOUNDARY. GustWind.model_dump() is scenario.configuration()['wind'], an input of the ADVANCED fingerprint and of the effective
identity: it holds numbers and enum keys only (speeds, gain, seed, z, band, N, spectrum exponent, class key, gust model id). The prose
(class label, bound source, forward-speed note, stress label, reference bounds, citations) and the derived float diagnostic
gust_variance_m2s2 are in GustWind.metadata(), which advanced/runner.advanced_metadata writes to metadata['advanced']['wind'], outside
every identity: editing a label or a citation changes no id.
"""
from copy import deepcopy

import numpy as np
from marine_sat_sim.environment.wind.steady import SteadyWind

NORMAL_MAX_MPS = 20.0
SEVERE_MAX_MPS = 41.2
SURVIVAL_MAX_MPS = 56.6
F_MIN_HZ = 1/600
F_MAX_HZ = 0.5
SPECTRUM_N = 0.468
DEFAULT_COMPONENTS = 256
GUST_MODEL_ID = 'FROYA_N003_LONGITUDINAL_SINGLE_POINT'         # enum key of the gust model (identity input)
GUST_MODEL_TEXT = 'Frøya / NORSOK N-003 longitudinal single-point spectrum (advanced/wind.py)'
IDENTITY_NOTE = 'labels, citations and derived diagnostics of the wind: outside every identity hash (configuration.wind holds the numbers and keys)'
STRESS_LABEL = 'WIND-ONLY STRESS — SEA STATE NOT CO-SCALED'
CLASS_NORMAL = 'NORMAL'
CLASS_SEVERE = 'SEVERE'
CLASS_SURVIVAL = 'SURVIVAL'
CLASS_OUTSIDE = 'OUTSIDE'
CLASS_LABELS = {
    CLASS_NORMAL: f'NORMAL OPERATING (<={NORMAL_MAX_MPS:g} m/s, SIMULATOR INPUT ENVELOPE — no physical basis)',
    CLASS_SEVERE: f'SEVERE OPERATING (REFERENCE: SAILOR 80 kt operational = {SEVERE_MAX_MPS} m/s)',
    CLASS_SURVIVAL: f'SURVIVAL / NON-TRACKING (REFERENCE: SAILOR 110 kt survival = {SURVIVAL_MAX_MPS} m/s) — tracking not evaluated',
    CLASS_OUTSIDE: f'OUTSIDE REFERENCE ENVELOPE (> {SURVIVAL_MAX_MPS} m/s) — REFUSED',
}
CLASS_BOUND_PROVENANCE = {
    CLASS_NORMAL: 'SIMULATOR INPUT ENVELOPE — the GUI/model input limit; no physical basis',
    CLASS_SEVERE: 'REFERENCE PRODUCT — Cobham SAILOR data sheets, 80 kt operational; NOT a universal limit, NOT MarineSat evidence',
    CLASS_SURVIVAL: 'REFERENCE PRODUCT — Cobham SAILOR data sheets, 110 kt survival; NOT a universal limit, NOT MarineSat evidence',
    CLASS_OUTSIDE: 'above the highest reference-product figure (SAILOR 110 kt = 56.6 m/s); no source covers it',
}
BOUND_SOURCE = 'Cobham SAILOR data sheets (80 kt = 41.2 m/s operational, 110 kt = 56.6 m/s survival); outputs/master_completion/INDUSTRIAL_ANTENNA_REFERENCE.md'
FORWARD_SPEED_LABEL = 'VESSEL FORWARD-SPEED CONTRIBUTION NOT MODELLED'
TRACKING_LIMIT_REGION = 'TRACKING-LIMIT REGION'
BELOW_TRACKING_LIMIT = 'BELOW STUDY TRACKING LIMIT'
NOT_DETERMINED = 'NOT DETERMINED'
NOT_EVALUATED_CLASS = 'NOT EVALUATED (survival / outside class)'
REFERENCE_BOUNDS = {
    'label': 'REFERENCE ONLY — NOT MARINESAT EVIDENCE',
    'severe_operating_upper_mps': SEVERE_MAX_MPS,
    'survival_upper_mps': SURVIVAL_MAX_MPS,
    'source': BOUND_SOURCE,
}
PROVENANCE = {
    'spectrum_form_and_constants': {
        'label': 'LITERATURE — SECONDARY SOURCES',
        'sources': ['SINTEF SIMA/SIMO "ISO 19901-1 wind spectrum" https://sima.sintef.no/docs/latest/simo/modelling/environment/wind/ISO199011Wind.html',
                    'Jeans 2024, Wind Energy Science 9, 2001'],
        'note': 'constants match the SIMO/SINTEF ISO 19901-1 page (secondary source)',
        'standard_text': 'PRIMARY STANDARD TEXT (ISO 19901-1 / NORSOK N-003) NOT READ'},
    'frequency_band_hz': {'label': 'LITERATURE — SECONDARY SOURCES', 'value': [F_MIN_HZ, F_MAX_HZ],
        'note': 'from the SIMO implementation; not verified against the standard text'},
    'u0_definition': {'label': 'ASSUMED',
        'note': 'U0 = 1-hour mean at 10 m ASSUMED (ISO; original Froya: 40 min); the project wind speed is taken as U0, NO averaging-period conversion'},
    'height_z_m': {'label': 'ASSUMED', 'note': 'antenna height UNKNOWN'},
    'n_components': {'label': 'ASSUMED'},
    'spatial_extent': {'label': 'SINGLE-POINT, LONGITUDINAL ONLY', 'note': 'one uniform gust along the mean direction; no spatial coherence over the dish'},
    'lateral_vertical_above_0p5hz': {'label': 'NOT MODELLED',
        'note': 'verification recommends NOT adding it: a 0.5 Hz eddy is ~20 m, much larger than a ~1 m radome, so the effect is second-order'},
    'apparent_wind': {'label': 'NOT MODELLED', 'note': FORWARD_SPEED_LABEL + '; the vessel model has zero mean forward speed, no headway is invented'},
    'component_frequencies': {'label': 'SOFTWARE CHOICE',
        'note': 'N equal bins over the band; one frequency per bin drawn uniformly inside it (seeded), so a run has no repetition from equal '
                'spacing (equally spaced components repeat after 1/df = 512 s for N=256); same seed = same sequence'},
    'class_bounds': {'label': 'REFERENCE-PRODUCT-DERIVED', 'note': BOUND_SOURCE + '; the 20 m/s NORMAL bound is the simulator input envelope'},
    'validity_note': {'label': 'EXTRAPOLATED',
        'note': 'secondary sources: near-neutral conditions; the validity range of the spectrum is NOT verified against the standard'},
    'verification': 'SOFTWARE-VERIFIED — NOT PHYSICALLY VALIDATED',
}

def validity_class(speed_m_s: float) -> str:
    """Machine key (NORMAL / SEVERE / SURVIVAL / OUTSIDE) of a mean wind speed; bounds are reference-only, not MarineSat evidence."""
    if speed_m_s <= NORMAL_MAX_MPS:
        return CLASS_NORMAL
    if speed_m_s <= SEVERE_MAX_MPS:
        return CLASS_SEVERE
    if speed_m_s <= SURVIVAL_MAX_MPS:
        return CLASS_SURVIVAL
    return CLASS_OUTSIDE

def validity_label(speed_m_s: float) -> str:
    """Display label of the class of a speed (names the reference source of its bound)."""
    return CLASS_LABELS[validity_class(speed_m_s)]

def bound_provenance(speed_m_s: float) -> str:
    return CLASS_BOUND_PROVENANCE[validity_class(speed_m_s)]

def tracking_region(speed_m_s: float, vcrit_mps: float | None = None) -> str:
    """TRACKING-LIMIT REGION when V > Vcrit (a study's critical speed) inside the operating classes; NOT DETERMINED without a Vcrit."""
    if vcrit_mps is None:
        return NOT_DETERMINED
    if validity_class(speed_m_s) in (CLASS_SURVIVAL, CLASS_OUTSIDE):
        return NOT_EVALUATED_CLASS
    return TRACKING_LIMIT_REGION if speed_m_s > vcrit_mps else BELOW_TRACKING_LIMIT

def froya_psd(f, u0: float, z_m: float = 10.0) -> np.ndarray:
    """One-sided longitudinal spectrum S(f), m^2/s^2/Hz."""
    f = np.asarray(f, dtype=float)
    if u0 <= 0:
        return np.zeros_like(f)
    fm = 172*f*(z_m/10)**(2/3)*(u0/10)**-0.75
    return 320*(u0/10)**2*(z_m/10)**0.45/(1+fm**SPECTRUM_N)**(5/(3*SPECTRUM_N))

class GustWind:
    """Wraps a SteadyWind; gust acts only along the mean direction, uniform in space."""

    def __init__(self, base: SteadyWind, mean_speed_mps: float, gain: float, seed: int, z_m: float, n_components: int):
        self.base = base
        self.mean_speed_mps = mean_speed_mps
        self.gain = gain
        self.seed = seed
        self.z_m = z_m
        self.n_components = n_components
        self.direction_rad = base.direction_rad
        self.rho_air = base.rho_air
        self._override = mean_speed_mps != base.speed_mps
        df = (F_MAX_HZ-F_MIN_HZ)/n_components
        rng = np.random.default_rng(seed)
        self.phase = rng.uniform(0, 2*np.pi, n_components)
        self.freq_hz = F_MIN_HZ+(np.arange(n_components)+rng.uniform(0, 1, n_components))*df
        self.amplitude = gain*np.sqrt(2*froya_psd(self.freq_hz, mean_speed_mps, z_m)*df)

    @property
    def speed_mps(self) -> float:
        return self.mean_speed_mps

    @property
    def gust_enabled(self) -> bool:
        return self.gain != 0

    @property
    def variance(self) -> float:
        return float(np.sum(self.amplitude**2)/2)

    def gust(self, t: float) -> float:
        """Longitudinal fluctuation u'(t), m/s; pure function of t."""
        if not self.gust_enabled:
            return 0.0
        return float(np.sum(self.amplitude*np.cos(2*np.pi*self.freq_hz*t+self.phase)))

    def velocity(self, t: float, position_ned: np.ndarray) -> np.ndarray:
        if not self.gust_enabled and not self._override:
            return self.base.velocity(t, position_ned)
        speed = self.mean_speed_mps+self.gust(t)
        return speed*np.array([np.cos(self.direction_rad), np.sin(self.direction_rad), 0])

    def columns(self, t: float) -> dict[str, float]:
        g = self.gust(t)
        return {'wind_mean_speed_mps': self.mean_speed_mps, 'wind_gust_mps': g,
                'wind_instant_speed_mps': self.mean_speed_mps+g}

    def model_dump(self) -> dict:
        """Identity input (scenario.configuration()['wind']): numbers and enum keys only. Prose and diagnostics: metadata()."""
        data = self.base.model_dump()
        data.update(speed_mps=self.mean_speed_mps, base_speed_mps=self.base.speed_mps, gust_model=GUST_MODEL_ID, gust_gain=self.gain,
            gust_seed=self.seed, z_m=self.z_m, n_components=self.n_components,
            f_min_hz=F_MIN_HZ, f_max_hz=F_MAX_HZ, spectrum_n=SPECTRUM_N, validity_class=validity_class(self.mean_speed_mps))
        return data

    def metadata(self) -> dict:
        """Labels, citations and the derived variance of this wind (a private copy): metadata['advanced']['wind'], outside every identity."""
        return dict(gust_model=GUST_MODEL_ID, gust_model_text=GUST_MODEL_TEXT, validity_class=validity_class(self.mean_speed_mps),
                    validity_label=validity_label(self.mean_speed_mps), bound_provenance=bound_provenance(self.mean_speed_mps),
                    vessel_forward_speed=FORWARD_SPEED_LABEL, stress_label=STRESS_LABEL if self.mean_speed_mps > NORMAL_MAX_MPS else None,
                    reference_bounds=deepcopy(REFERENCE_BOUNDS), provenance=deepcopy(PROVENANCE), gust_variance_m2s2=self.variance,
                    note=IDENTITY_NOTE)

def build(base_wind: SteadyWind, speed_m_s: float | None = None, gain: float = 0.0, seed: int = 0,
          z_m: float = 10.0, n_components: int = DEFAULT_COMPONENTS) -> GustWind:
    """Validate parameters and wrap base_wind; speed_m_s None keeps the base speed."""
    speed = base_wind.speed_mps if speed_m_s is None else speed_m_s
    for name, v in (('speed_m_s', speed), ('gain', gain), ('z_m', z_m)):
        if isinstance(v, bool) or not np.isfinite(v):
            raise ValueError(f'{name} must be finite')
    if speed < 0:
        raise ValueError('speed_m_s must be >= 0')
    if gain < 0:
        raise ValueError('gain must be >= 0')
    if z_m <= 0:
        raise ValueError('z_m must be > 0')
    if validity_class(speed) == CLASS_OUTSIDE:
        raise ValueError(f'speed {speed} m/s is {CLASS_LABELS[CLASS_OUTSIDE]}; bound source: {BOUND_SOURCE}')
    if isinstance(n_components, bool) or int(n_components) != n_components or n_components < 1:
        raise ValueError('n_components must be an integer >= 1')
    if isinstance(seed, bool) or int(seed) != seed or seed < 0:
        raise ValueError('seed must be an integer >= 0')
    return GustWind(base_wind, float(speed), float(gain), int(seed), float(z_m), int(n_components))
