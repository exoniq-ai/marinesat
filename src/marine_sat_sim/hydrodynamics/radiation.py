"""Finite-band cosine transform and cutoff-history implicit Newmark Cummins solver."""
from dataclasses import dataclass
from time import perf_counter
import numpy as np
from scipy.linalg import cho_factor, cho_solve
from .response import coefficients


def radiation_kernel(dataset, dt_s, cutoff_s, heading=0.):
    if not np.isfinite(dt_s) or not np.isfinite(cutoff_s) or dt_s <= 0 or cutoff_s < dt_s:
        raise ValueError('positive step and cutoff >= step required')
    if dataset.frequency_rad_s[0] != 0:
        raise ValueError('kernel requires explicit B at zero frequency; no low-band extrapolation')
    if dataset.frequency_rad_s[-1]*dt_s >= np.pi:
        raise ValueError('kernel step violates frequency-band Nyquist limit')
    ratio = cutoff_s/dt_s
    if not np.isclose(ratio, round(ratio), rtol=0, atol=1e-8):
        raise ValueError('cutoff must be an integer number of steps')
    times = np.arange(round(ratio)+1)*dt_s
    w = dataset.frequency_rad_s
    weights = np.r_[np.diff(w)[0]/2, (w[2:]-w[:-2])/2, np.diff(w)[-1]/2]
    b = np.array([coefficients(dataset, omega, heading)[1] for omega in w])
    kernel = np.empty((len(times), 6, 6))
    for start in range(0, len(times), 256):
        kernel[start:start+256] = ((2/np.pi*np.cos(times[start:start+256, None]*w)*weights)@b.reshape(len(w), 36)).reshape(-1, 6, 6)
    return times, kernel


@dataclass
class Trajectory:
    time: np.ndarray
    displacement: np.ndarray
    velocity: np.ndarray
    acceleration: np.ndarray
    excitation: np.ndarray
    radiation: np.ndarray  # left-hand resisting term, not applied force
    restoring: np.ndarray  # left-hand resisting term
    profile: dict


class CumminsSolver:
    """Zero prehistory. O(N min(N,Ncut) * 36), future RadiationMemory protocol seam.

    Kernel endpoint at current velocity is implicit. Newmark beta=1/4,gamma=1/2.
    No last-frequency substitution for A_inf; no nonlinear old vessel terms reused.
    """
    def __init__(self, dataset, dt_s=.02, cutoff_s=12., heading=0.):
        if dataset.infinite_added_mass is None:
            raise ValueError('Cummins requires explicitly supplied A_inf')
        if dataset.metadata.vessel_speed_m_s != 0:
            raise NotImplementedError('forward-speed radiation formulation not implemented')
        self.dataset, self.dt_s, self.cutoff_s = dataset, dt_s, cutoff_s
        self.kernel_time, self.kernel = radiation_kernel(dataset, dt_s, cutoff_s, heading)

    def run(self, forces, initial_displacement=None, initial_velocity=None):
        force = np.asarray(forces, float)
        if force.ndim != 2 or force.shape[1] != 6 or len(force) < 2 or not np.all(np.isfinite(force)):
            raise ValueError('finite forces [N>=2,6] required')
        dt, kernel = self.dt_s, self.kernel
        mass = self.dataset.rigid_body_mass_matrix+self.dataset.infinite_added_mass
        restoring = self.dataset.hydrostatic_restoring
        x = np.zeros_like(force); v = np.zeros_like(force); a = np.zeros_like(force); memory = np.zeros_like(force)
        for value, target in ((initial_displacement, x), (initial_velocity, v)):
            if value is not None:
                value = np.asarray(value, float)
                if value.shape != (6,) or not np.all(np.isfinite(value)):
                    raise ValueError('initial state must be finite six-vector')
                target[0] = value
        a[0] = np.linalg.solve(mass, force[0]-restoring@x[0])
        effective = cho_factor(mass+dt**2/4*restoring+dt**2/4*kernel[0])
        start = perf_counter()
        for n in range(1, len(force)):
            m = min(n, len(kernel)-1)
            past = v[n-m:n][::-1]
            known = dt*(np.einsum('kij,kj->i', kernel[1:m+1], past)-.5*kernel[m]@past[-1])
            xp = x[n-1]+dt*v[n-1]+dt**2/4*a[n-1]
            vp = v[n-1]+dt/2*a[n-1]
            a[n] = cho_solve(effective, force[n]-restoring@xp-known-dt/2*kernel[0]@vp)
            x[n] = xp+dt**2/4*a[n]
            v[n] = vp+dt/2*a[n]
            memory[n] = known+dt/2*kernel[0]@v[n]
        elapsed = perf_counter()-start
        if not np.all(np.isfinite(x)) or not np.all(np.isfinite(a)):
            raise FloatingPointError('nonfinite Cummins state')
        return Trajectory(np.arange(len(force))*dt, x, v, a, force.copy(), memory, x@restoring.T,
            dict(integration_wall_s=elapsed, steps=len(force)-1, dt_s=dt, cutoff_s=self.cutoff_s,
                 complexity='O(N min(N,Ncut) 36)', history_policy='zero prehistory; hard time cutoff',
                 frequency_tail='B beyond supplied band set to zero for transform only; no extrapolated coefficients'))
