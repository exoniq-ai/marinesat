"""Independent analytic and rejection tests; no vessel-validation assertions."""
from dataclasses import replace
import numpy as np
import pytest
from marine_sat_sim.hydrodynamics import *
from marine_sat_sim.hydrodynamics.fixture import oscillator_fixture
from marine_sat_sim.hydrodynamics.importers import save_npz, load_npz, save_csv, load_csv, convert_source
from marine_sat_sim.environment.waves.jonswap import JONSWAP, JONSWAPParameters
from marine_sat_sim.scenarios.hydrodynamic_demo import HydroMotion, HydrodynamicDemo
from marine_sat_sim.core.simulation_engine import SimulationEngine


@pytest.fixture(scope='module')
def data():
    return oscillator_fixture()


@pytest.mark.parametrize('field,value', [
    ('rigid_body_mass_matrix', np.eye(5)), ('hydrostatic_restoring', -np.eye(6)),
    ('rigid_body_mass_matrix', np.zeros((6, 6))), ('infinite_added_mass', -100*np.eye(6)),
    ('frequency_rad_s', [0, 2, 1]), ('frequency_rad_s', [0, 1, 1]),
    ('heading_rad', [0, 2*np.pi]), ('heading_rad', [np.nan]),
    ('excitation_force_complex', np.zeros((4, 3, 5)))])
def test_dataset_rejections(data, field, value):
    with pytest.raises(ValueError):
        replace(data, **{field: value})


def test_symmetry_damping_finite(data):
    bad = data.rigid_body_mass_matrix.copy(); bad[0, 1] = 1
    with pytest.raises(ValueError): replace(data, rigid_body_mass_matrix=bad)
    bad = data.radiation_damping.copy(); bad[0, 0, 0] = -1
    with pytest.raises(ValueError): replace(data, radiation_damping=bad)
    bad = data.added_mass.copy(); bad[0, 0, 0] = np.nan
    with pytest.raises(ValueError): replace(data, added_mass=bad)
    with pytest.raises(ValueError): data.frequency_rad_s[0] = 1


def test_metadata_required(data):
    meta = data.metadata.model_dump(); del meta['units']
    with pytest.raises(ValueError): replace(data, metadata=meta)
    meta = data.metadata.model_dump(); meta['dof_order'] = ('heave',)*6
    with pytest.raises(ValueError): replace(data, metadata=meta)


@pytest.mark.parametrize('format', ['npz', 'csv'])
def test_import_roundtrip_and_missing_element(tmp_path, format):
    data = oscillator_fixture([0, 1, 2])
    path = tmp_path/f'data.{format}'
    save, load = (save_npz, load_npz) if format == 'npz' else (save_csv, load_csv)
    save(data, path); restored = load(path)
    np.testing.assert_array_equal(restored.excitation_force_complex, data.excitation_force_complex)
    assert restored.metadata == data.metadata
    if format == 'csv':
        lines = path.read_text().splitlines(); path.write_text('\n'.join(lines[:-1]))
        with pytest.raises(ValueError): load(path)


def test_explicit_conversions():
    data = oscillator_fixture([0, 1, 2])
    magnitude_phase = np.zeros((4, 3, 6, 2)); magnitude_phase[..., 0] = 2; magnitude_phase[..., 1] = 90
    converted = convert_source(frequency=data.frequency_rad_s/(2*np.pi), headings=[0, 90, 180, 270],
        mass=data.rigid_body_mass_matrix, added_mass=data.added_mass, damping=data.radiation_damping,
        restoring=data.hydrostatic_restoring, excitation_values=magnitude_phase,
        metadata=data.metadata.model_dump(), source_frame='forward_port_up', frequency_unit='Hz',
        angle_unit='deg', phase_convention='exp(-iwt)', excitation_representation='magnitude_phase',
        infinite_added_mass=data.infinite_added_mass)
    np.testing.assert_allclose(converted.frequency_rad_s, [0, 1, 2])
    np.testing.assert_allclose(converted.excitation_force_complex[0, 0], -2j*np.array([1,-1,-1,1,-1,-1]), atol=1e-15)
    assert converted.metadata.conversions


def test_interpolation_grid_midpoint_periodic(data):
    np.testing.assert_allclose(coefficients(data, 1, 0)[0], data.added_mass[50])
    np.testing.assert_allclose(coefficients(data, 1.01, 0)[1], (data.radiation_damping[50]+data.radiation_damping[51])/2)
    np.testing.assert_allclose(coefficients(data, 1, 2*np.pi)[2], coefficients(data, 1, 0)[2])
    x = data.excitation_force_complex.copy(); x[1] *= 3
    custom = replace(data, excitation_force_complex=x)
    np.testing.assert_allclose(coefficients(custom, 1, np.pi/4)[2], 2*x[0, 50])
    # Real/imag interpolation across +/-179 degrees must not cross zero phase.
    x[0] = np.exp(1j*np.deg2rad(179)); x[1] = np.exp(-1j*np.deg2rad(179))
    assert coefficients(replace(data, excitation_force_complex=x), 1, np.pi/4)[2][0].real < -.99


def test_extrapolation_errors(data):
    for w in [-1, 81, np.nan]:
        with pytest.raises(ValueError): coefficients(data, w, 0)
    restricted = replace(data, metadata=data.metadata.model_copy(update={'periodic_headings': False}))
    with pytest.raises(ValueError): coefficients(restricted, 1, 6)


def test_encounter():
    np.testing.assert_array_equal(encounter_frequency([1, 2], 0, 0), [1, 2])
    assert encounter_frequency(1, 2, 0) == pytest.approx(1-2/9.80665)
    assert encounter_frequency(1, 2, np.pi) == pytest.approx(1+2/9.80665)
    with pytest.raises(ValueError): encounter_frequency(2, 10, 0)
    with pytest.raises(NotImplementedError): encounter_frequency(1, 0, 0, 30)


def test_one_dof_analytical_rao():
    data = oscillator_fixture([0, 1, 2])
    # Six identical independent instances of m=2,a=.5,b=.7,c=4,F/a=1.
    data = replace(data, rigid_body_mass_matrix=2*np.eye(6), added_mass=np.tile(.5*np.eye(6), (3,1,1)),
        radiation_damping=np.tile(.7*np.eye(6), (3,1,1)), hydrostatic_restoring=4*np.eye(6),
        excitation_force_complex=np.ones((4,3,6), complex))
    expected = 1/(4-1.3**2*2.5+1j*1.3*.7)
    np.testing.assert_allclose(rao(data, 1.3, 0)[0], expected, rtol=1e-14)
    with pytest.raises(ValueError): rao(data, 1, 0, condition_limit=1)


def test_spectral_independent(data):
    wave = JONSWAP(JONSWAPParameters(hs_m=1, tp_s=7, bins=64))
    result = spectral_response(data, wave)
    direct = np.zeros(6)
    for w, density, width in zip(wave.omega, wave.spectrum, wave.weights):
        a, b, x = coefficients(data, w, 0)
        h = x/(np.diag(data.hydrostatic_restoring)-w*w*np.diag(data.rigid_body_mass_matrix+a)+1j*w*np.diag(b))
        direct += abs(h)**2*density*width
    np.testing.assert_allclose(result['rms'], np.sqrt(direct), rtol=1e-14)
    np.testing.assert_allclose(result['cross_spectrum'], result['cross_spectrum'].conj().swapaxes(1,2))


def test_excitation_same_phases(data):
    wave = JONSWAP(JONSWAPParameters(hs_m=1, tp_s=7, bins=16))
    expected = sum(np.real(coefficients(data, w, 0)[2]*amp*np.exp(1j*(w*2.3+phase)))
                   for w, amp, phase in zip(wave.omega, wave.amplitudes, wave.phases))
    np.testing.assert_allclose(excitation(data, wave, 2.3), expected, atol=1e-14)


def test_kernel_transform_and_equilibrium(data):
    solver = CumminsSolver(data, .02, 12)
    exact = np.exp(-1.2*solver.kernel_time)[:,None,None]*(.8*data.rigid_body_mass_matrix)
    np.testing.assert_allclose(solver.kernel, exact, atol=.16)  # finite 80 rad/s tail: <1% of K(0)
    np.testing.assert_allclose(solver.kernel, solver.kernel.swapaxes(1,2))
    assert np.max(abs(solver.kernel[-1])) < .001
    trajectory = solver.run(np.zeros((101,6)))
    np.testing.assert_array_equal(trajectory.displacement, 0)
    with pytest.raises(ValueError): CumminsSolver(replace(data, infinite_added_mass=None))


def test_regular_frequency_time(data):
    w = 1.; solver = CumminsSolver(data, .02, 12)
    times = np.arange(15001)*.02
    x = coefficients(data, w, 0)[2]
    tr = solver.run(np.real(np.exp(1j*w*times[:,None])*x))
    selected = times >= 150
    basis = np.c_[np.cos(w*times[selected]), np.sin(w*times[selected]), np.ones(sum(selected))]
    fit = np.linalg.lstsq(basis, tr.displacement[selected], rcond=None)[0]
    measured = fit[0]-1j*fit[1]
    expected = rao(data, w, 0)[0]
    assert np.max(abs(abs(measured)/abs(expected)-1)) < .02
    assert np.max(abs(np.angle(measured/expected))) < .02


def test_hydro_mount_adapter_and_short_chain(data):
    wave = JONSWAP(JONSWAPParameters(hs_m=.3, tp_s=7, bins=16))
    solver = CumminsSolver(data, .02, 12)
    tr = solver.run(excitation(data, wave, np.arange(11)*.02))
    motion = HydroMotion(tr)
    state, derivative = motion.sample(.08)
    delta = 1e-6
    numeric = (motion.sample(.08+delta)[0]-motion.sample(.08-delta)[0])/(2*delta)
    np.testing.assert_allclose(derivative, numeric, atol=1e-8)
    demo = HydrodynamicDemo(data, wave, tr)
    rows = SimulationEngine(.002, .1).run(demo)
    assert len(rows) == 51
    assert rows[-1]['vessel_heave_m'] == pytest.approx(motion.sample(.1)[0][2])
    assert np.isfinite(rows[-1]['pointing_error_deg'])
    assert rows[-1]['az_motor_current_A'] != 0


def test_long_spectral_time_rms(data):
    from marine_sat_sim.hydrodynamics.verification import verify_long_spectrum
    assert verify_long_spectrum(data)['passed']


def test_hydro_convergence(data):
    from marine_sat_sim.hydrodynamics.verification import verify_convergence
    assert verify_convergence(data)['passed']


def test_heading_dependent_matrices_and_nonperiodic():
    data = oscillator_fixture([0, 1, 2])
    a = np.tile(data.added_mass, (4,1,1,1)); b = np.tile(data.radiation_damping, (4,1,1,1))
    a[1] *= 2; b[1] *= 2
    dependent = replace(data, added_mass=a, radiation_damping=b)
    np.testing.assert_allclose(coefficients(dependent, 1, np.pi/4)[0], 1.5*data.added_mass[1])
    np.testing.assert_allclose(coefficients(dependent, 1, np.pi/4)[1], 1.5*data.radiation_damping[1])
    single = replace(data, heading_rad=np.array([0.]), excitation_force_complex=data.excitation_force_complex[:1])
    np.testing.assert_allclose(coefficients(single, 1, 2)[2], data.excitation_force_complex[0,1])
    restricted = replace(data, metadata={**data.metadata.model_dump(), 'periodic_headings':False})
    np.testing.assert_allclose(coefficients(restricted, 1, 3*np.pi/2)[2], data.excitation_force_complex[-1,1])


def test_import_duplicate_and_complex_rejection(tmp_path):
    data = oscillator_fixture([0, 1, 2]); path = tmp_path/'bad.csv'
    save_csv(data, path)
    contents = path.read_text(); lines = contents.splitlines()
    path.write_text(contents+lines[1]+'\n')
    with pytest.raises(ValueError): load_csv(path)
    lines[1] = 'frequency_rad_s,0,0,1'
    path.write_text('\n'.join(lines))
    with pytest.raises(ValueError): load_csv(path)


def test_invalid_solver_and_wave_inputs(data):
    with pytest.raises(ValueError): radiation_kernel(data, .1, 12)
    with pytest.raises(ValueError): radiation_kernel(data, .02, 12.001)
    with pytest.raises(ValueError): radiation_kernel(data, -1, 12)
    nonzero_start = replace(data, frequency_rad_s=data.frequency_rad_s+.001)
    with pytest.raises(ValueError): radiation_kernel(nonzero_start, .02, 12)
    moving = replace(data, metadata={**data.metadata.model_dump(), 'vessel_speed_m_s':1.})
    with pytest.raises(NotImplementedError): CumminsSolver(moving)
    wave = JONSWAP(JONSWAPParameters(hs_m=1, tp_s=7, bins=16))
    with pytest.raises(ValueError): spectral_response(moving, wave)
    with pytest.raises(ValueError): excitation(data, wave, [np.nan])
    solver = CumminsSolver(data)
    with pytest.raises(ValueError): solver.run(np.zeros((2,5)))
    with pytest.raises(ValueError): solver.run(np.zeros((2,6)), initial_velocity=[1,2])
    tr = solver.run(np.zeros((2,6)), initial_displacement=np.ones(6), initial_velocity=np.ones(6))
    assert np.all(np.isfinite(tr.displacement))
    with pytest.raises(ValueError): HydroMotion(tr).sample(1)


def test_singular_impedance_rejected():
    data = oscillator_fixture([0,1,2])
    data = replace(data, added_mass=np.zeros((3,6,6)), radiation_damping=np.zeros((3,6,6)),
                   hydrostatic_restoring=data.rigid_body_mass_matrix)
    with pytest.raises(ValueError, match='ill-conditioned'): rao(data, 1, 0)


def test_coupled_coordinate_covariance():
    # Off-diagonal M/A/B/C must not be reduced to scalar channels in FD or Cummins.
    data = oscillator_fixture()
    q = np.eye(6); angle=.4; q[:2,:2] = [[np.cos(angle),-np.sin(angle)],[np.sin(angle),np.cos(angle)]]
    transformed = replace(data, rigid_body_mass_matrix=q@data.rigid_body_mass_matrix@q.T,
        added_mass=q@data.added_mass@q.T, radiation_damping=q@data.radiation_damping@q.T,
        hydrostatic_restoring=q@data.hydrostatic_restoring@q.T, infinite_added_mass=q@data.infinite_added_mass@q.T,
        excitation_force_complex=np.einsum('ij,hwj->hwi',q,data.excitation_force_complex))
    np.testing.assert_allclose(rao(transformed, 1, 0)[0], q@rao(data, 1, 0)[0], atol=1e-13)
    times = np.arange(101)*.02; f = np.cos(times[:,None])*np.arange(1,7)
    original = CumminsSolver(data).run(f)
    rotated = CumminsSolver(transformed).run(f@q.T)
    np.testing.assert_allclose(rotated.displacement, original.displacement@q.T, atol=1e-12)


def test_missing_restoring_and_complex_matrix(data):
    with pytest.raises(ValueError): replace(data, hydrostatic_restoring=None)
    with pytest.raises(ValueError): replace(data, rigid_body_mass_matrix=None)
    with pytest.raises(ValueError): replace(data, radiation_damping=data.radiation_damping.astype(complex)+1j)


def test_relative_wave_and_vessel_heading(data):
    wave = JONSWAP(JONSWAPParameters(hs_m=1, tp_s=7, bins=16, direction_rad=.7))
    reference = JONSWAP(JONSWAPParameters(hs_m=1, tp_s=7, bins=16))
    # Deliberately direction-sensitive excitation, not the symmetric default fixture.
    values = data.excitation_force_complex.copy(); values[1] *= 2
    directional = replace(data, excitation_force_complex=values)
    np.testing.assert_allclose(excitation(directional,wave,1.,vessel_heading_rad=.7),excitation(directional,reference,1.))
    np.testing.assert_allclose(spectral_response(directional,wave,vessel_heading_rad=.7)['rms'],
                               spectral_response(directional,reference)['rms'])
