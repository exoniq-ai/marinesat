"""Separate field realization from generalized body-frame load interfaces."""
from typing import Protocol
import numpy as np
from marine_sat_sim.core.validation import array

class WaveLoadModel(Protocol):
    """Future excitation/RAO adapters must declare force-vs-motion semantics."""
    def load(self, t: float, eta: np.ndarray, nu: np.ndarray) -> np.ndarray: ...

class SyntheticWaveLoadModel:
    """Independent harmonic test wrench, NOT a wave-to-force transfer model."""
    source = 'synthetic'
    def __init__(self, amplitudes, frequencies, phases):
        self.amplitudes = array(amplitudes, (6,)).copy()
        self.frequencies = array(frequencies, (6,)).copy()
        self.phases = array(phases, (6,)).copy()
        if np.any(self.frequencies < 0):
            raise ValueError('Negative frequency')

    def load(self, t: float, eta: np.ndarray, nu: np.ndarray) -> np.ndarray:
        """Body-origin test forces [N] and moments [Nm]; independent of JONSWAP."""
        if not np.isfinite(t):
            raise ValueError('Nonfinite time')
        return self.amplitudes*np.sin(self.frequencies*t+self.phases)
