"""Complex FD response and phase-consistent long-crested wave forcing."""
import numpy as np


def coefficients(dataset, omega, heading):
    if not np.isfinite(omega) or not dataset.frequency_rad_s[0] <= omega <= dataset.frequency_rad_s[-1]:
        raise ValueError('frequency extrapolation prohibited')
    if not np.isfinite(heading):
        raise ValueError('nonfinite heading')
    grid = dataset.heading_rad
    if dataset.metadata.periodic_headings:
        heading = (heading-grid[0]) % (2*np.pi)+grid[0]
        extended = np.r_[grid, grid[0]+2*np.pi]
    else:
        if not grid[0] <= heading <= grid[-1]:
            raise ValueError('heading extrapolation prohibited')
        extended = grid
    def along_frequency(value):
        index = min(np.searchsorted(dataset.frequency_rad_s, omega, side='right')-1, len(dataset.frequency_rad_s)-2)
        weight = (omega-dataset.frequency_rad_s[index])/np.diff(dataset.frequency_rad_s)[index]
        return (1-weight)*value[index]+weight*value[index+1]
    def interpolate(value, heading_dependent):
        if not heading_dependent:
            return along_frequency(value)
        if len(grid) == 1:
            return along_frequency(value[0])
        index = min(np.searchsorted(extended, heading, side='right')-1, len(extended)-2)
        weight = (heading-extended[index])/(extended[index+1]-extended[index])
        return (1-weight)*along_frequency(value[index])+weight*along_frequency(value[(index+1) % len(grid)])
    return (interpolate(dataset.added_mass, dataset.added_mass.ndim == 4),
            interpolate(dataset.radiation_damping, dataset.radiation_damping.ndim == 4),
            interpolate(dataset.excitation_force_complex, True))


def encounter_frequency(omega, speed_m_s, relative_propagation_rad, depth_m='infinite', gravity=9.80665):
    """Phase wt-k.x(t) gives we=w-k U cos(mu). Finite depth intentionally unavailable."""
    w = np.asarray(omega, float)
    if not np.all(np.isfinite(w)) or np.any(w <= 0) or not np.isfinite(speed_m_s) or speed_m_s < 0:
        raise ValueError('positive finite frequency/nonnegative speed required')
    if not np.isfinite(relative_propagation_rad) or not np.isfinite(gravity) or gravity <= 0:
        raise ValueError('invalid heading/gravity')
    if depth_m != 'infinite':
        raise NotImplementedError('finite-depth dispersion adapter required')
    result = w-w*w/gravity*speed_m_s*np.cos(relative_propagation_rad)
    if np.any(result <= 0):
        raise ValueError('zero/negative encounter frequency unsupported; no absolute-value folding')
    return result


def rao(dataset, omega_encounter, heading, condition_limit=1e12):
    if omega_encounter <= 0 or not np.isfinite(condition_limit) or condition_limit <= 1:
        raise ValueError('positive encounter frequency and valid conditioning limit required')
    a, b, x = coefficients(dataset, omega_encounter, heading)
    impedance = dataset.hydrostatic_restoring-omega_encounter**2*(dataset.rigid_body_mass_matrix+a)+1j*omega_encounter*b
    condition = float(np.linalg.cond(impedance))
    if not np.isfinite(condition) or condition > condition_limit:
        raise ValueError(f'ill-conditioned hydrodynamic impedance: {condition}')
    return np.linalg.solve(impedance, x), condition


def wave_transfer(dataset, wave, speed_m_s=0., vessel_heading_rad=0.):
    if not np.isclose(speed_m_s, dataset.metadata.vessel_speed_m_s, rtol=0, atol=1e-12):
        raise ValueError('speed does not match coefficient dataset; no silent zero-speed approximation')
    if not np.isfinite(vessel_heading_rad):
        raise ValueError('nonfinite vessel heading')
    heading = wave.parameters.direction_rad-vessel_heading_rad
    we = encounter_frequency(wave.omega, speed_m_s, heading, dataset.metadata.water_depth_m)
    return we, np.array([rao(dataset, w, heading)[0] for w in we])


def spectral_response(dataset, wave, speed_m_s=0., vessel_heading_rad=0.):
    we, transfer = wave_transfer(dataset, wave, speed_m_s, vessel_heading_rad)
    # Density/integration remain on intrinsic-frequency grid; moments use encounter frequency.
    spectrum = np.abs(transfer)**2*wave.spectrum[:, None]
    moments = np.array([np.sum(spectrum*wave.weights[:, None]*we[:, None]**j, axis=0) for j in range(3)])
    cross = transfer[:, :, None]*transfer[:, None, :].conj()*wave.spectrum[:, None, None]
    return dict(spectrum=spectrum, moments=moments, rms=np.sqrt(moments[0]),
        significant_amplitude=2*np.sqrt(moments[0]), significant_double_amplitude=4*np.sqrt(moments[0]),
        cross_spectrum=cross, transfer=transfer, encounter_frequency=we)


def excitation(dataset, wave, times, speed_m_s=0., vessel_heading_rad=0.):
    we, _ = wave_transfer(dataset, wave, speed_m_s, vessel_heading_rad)
    x = np.array([coefficients(dataset, w, wave.parameters.direction_rad-vessel_heading_rad)[2] for w in we])
    t = np.atleast_1d(np.asarray(times, float))
    if not np.all(np.isfinite(t)):
        raise ValueError('nonfinite excitation time')
    result = np.empty((len(t), 6))
    # Bounded workspace for long statistical runs; same JONSWAP amplitudes/phases.
    for start in range(0, len(t), 2048):
        phase = t[start:start+2048, None]*we+wave.phases
        result[start:start+2048] = np.real(np.exp(1j*phase)@(wave.amplitudes[:, None]*x))
    return result[0] if np.ndim(times) == 0 else result
