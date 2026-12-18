"""Hs-normalized one-sided angular-frequency JONSWAP spectrum; ref. Hasselmann 1973."""
import numpy as np
from pydantic import Field, model_validator
from marine_sat_sim.core.validation import Parameters

class JONSWAPParameters(Parameters):
    """Frequency bounds in rad/s; direction is propagation toward clockwise from north."""
    hs_m: float = Field(ge=0)
    tp_s: float = Field(gt=0)
    gamma: float = Field(default=3.3, ge=1)
    omega_min: float = Field(default=0.2, gt=0)
    omega_max: float = Field(default=4.0, gt=0)
    bins: int = Field(default=256, ge=16)
    seed: int = Field(default=42, ge=0)
    direction_rad: float = 0.0

    @model_validator(mode='after')
    def frequency_bounds(self):
        """Reject grids that do not contain the spectral peak."""
        if not self.omega_min < 2*np.pi/self.tp_s < self.omega_max:
            raise ValueError('Frequency range must contain peak')
        return self

class JONSWAP:
    """Discrete midpoint-bin realization; m0 uses identical quadrature weights."""
    def __init__(self, parameters: JONSWAPParameters):
        self.parameters = p = parameters
        edges = np.linspace(p.omega_min, p.omega_max, p.bins+1)
        self.weights = np.diff(edges)
        self.omega = (edges[:-1]+edges[1:])/2
        peak = 2*np.pi/p.tp_s
        sigma = np.where(self.omega <= peak, 0.07, 0.09)
        r = np.exp(-(self.omega-peak)**2/(2*sigma**2*peak**2))
        log_shape = -5*np.log(self.omega)-1.25*(peak/self.omega)**4+r*np.log(p.gamma)
        shape = np.exp(log_shape-log_shape.max())
        self.spectrum = shape * (p.hs_m**2/16) / np.dot(shape, self.weights)
        self.phases = np.random.default_rng(p.seed).uniform(0, 2*np.pi, p.bins)
        self.amplitudes = np.sqrt(2*self.spectrum*self.weights)

    @property
    def m0(self) -> float:
        """Discrete spectral variance, m²."""
        return float(np.dot(self.spectrum, self.weights))

    @property
    def hs_estimated(self) -> float:
        """Spectral significant wave height (not finite-record measured Hs)."""
        return 4*np.sqrt(self.m0)

    def elevation(self, t: float, north_m: float = 0, east_m: float = 0) -> float:
        """Deep-water travelling wave; positive upward, propagation direction explicit."""
        if not np.isfinite([t, north_m, east_m]).all():
            raise ValueError('Nonfinite wave coordinates')
        distance = north_m*np.cos(self.parameters.direction_rad)+east_m*np.sin(self.parameters.direction_rad)
        return float(self.amplitudes @ np.cos(self.omega*t-self.omega**2/9.80665*distance+self.phases))
