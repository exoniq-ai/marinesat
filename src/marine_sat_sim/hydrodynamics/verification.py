"""Predeclared software-verification gates. Never physical validation."""
import numpy as np
from .response import excitation, rao, coefficients, spectral_response
from .radiation import CumminsSolver
from marine_sat_sim.environment.waves.jonswap import JONSWAP, JONSWAPParameters

THRESHOLDS = dict(regular_amplitude_relative=.02, regular_phase_rad=.02,
    spectral_rms_relative=.05, displacement_m=.001, rotation_rad=.0001,
    acceleration_m_s2=.005, angular_acceleration_rad_s2=.001)


def verify_regular(dataset):
    omega = 1.
    times = np.arange(15001)*.02
    forcing = np.real(np.exp(1j*times[:,None]*omega)*coefficients(dataset, omega, 0)[2])
    tr = CumminsSolver(dataset, .02, 12).run(forcing)
    mask = times >= 150
    basis = np.c_[np.cos(omega*times[mask]), np.sin(omega*times[mask]), np.ones(mask.sum())]
    fit = np.linalg.lstsq(basis, tr.displacement[mask], rcond=None)[0]
    measured = fit[0]-1j*fit[1]; expected = rao(dataset, omega, 0)[0]
    amplitude = abs(abs(measured)/abs(expected)-1)
    phase = abs(np.angle(measured/expected))
    return dict(passed=bool(np.all(amplitude < THRESHOLDS['regular_amplitude_relative']) and
        np.all(phase < THRESHOLDS['regular_phase_rad'])), amplitude_relative_error=amplitude.tolist(),
        phase_error_rad=phase.tolist(), expected_magnitude=abs(expected).tolist(), measured_magnitude=abs(measured).tolist(),
        duration_s=300, discard_s=150, omega_rad_s=omega, profile=tr.profile)


def verify_long_spectrum(dataset):
    wave = JONSWAP(JONSWAPParameters(hs_m=1, tp_s=7, seed=42, bins=128))
    times = np.arange(102401)*.02  # 2048 s, not short antenna demonstration
    tr = CumminsSolver(dataset, .02, 12).run(excitation(dataset, wave, times))
    expected = spectral_response(dataset, wave)['rms']
    actual = np.sqrt(np.mean(tr.displacement[times >= 128]**2, axis=0))
    error = abs(actual/expected-1)
    return dict(passed=bool(np.all(error < THRESHOLDS['spectral_rms_relative'])),
        duration_s=2048, discard_s=128, record_s=1920, seed=42, bins=128,
        spectral_rms=expected.tolist(), time_rms=actual.tolist(), relative_error=error.tolist(),
        wave=wave.parameters.model_dump(), profile=tr.profile)


def verify_convergence(dataset):
    wave = JONSWAP(JONSWAPParameters(hs_m=1, tp_s=7, bins=128))
    trajectories = [CumminsSolver(dataset, dt, 12).run(excitation(dataset, wave, np.arange(round(60/dt)+1)*dt))
                    for dt in (.02, .01, .005)]
    comparisons = []
    for index, stride in [(0, 4), (1, 2)]:
        coarse, fine = trajectories[index], trajectories[2]
        dx = np.max(abs(coarse.displacement-fine.displacement[::stride]), axis=0)
        da = np.max(abs(coarse.acceleration-fine.acceleration[::stride]), axis=0)
        passed = np.all(dx[:3] < THRESHOLDS['displacement_m']) and np.all(dx[3:] < THRESHOLDS['rotation_rad'])
        passed = passed and np.all(da[:3] < THRESHOLDS['acceleration_m_s2']) and np.all(da[3:] < THRESHOLDS['angular_acceleration_rad_s2'])
        comparisons.append(dict(dt_s=coarse.profile['dt_s'], displacement_max_error=dx.tolist(),
            acceleration_max_error=da.tolist(), passed=bool(passed)))
    return dict(passed=all(item['passed'] for item in comparisons), thresholds=THRESHOLDS,
        duration_s=60, steps_s=[.02,.01,.005], comparisons=comparisons,
        profiles=[item.profile for item in trajectories],
        scope='hydrodynamic integration and sampled convolution only; antenna inherits v0.2 convergence evidence')
