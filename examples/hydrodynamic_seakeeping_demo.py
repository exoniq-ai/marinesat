"""Generate synthetic 0.3 evidence without altering 0.1/0.2 artifacts.

Run from project root: python examples/hydrodynamic_seakeeping_demo.py
"""
import os
from pathlib import Path
os.environ.setdefault('MPLCONFIGDIR', str(Path('outputs/.matplotlib').resolve()))
import argparse
import hashlib
import importlib.metadata
import json
import platform
import numpy as np
from marine_sat_sim.hydrodynamics.fixture import oscillator_fixture
from marine_sat_sim.hydrodynamics.importers import save_npz
from marine_sat_sim.hydrodynamics.response import rao, excitation, spectral_response
from marine_sat_sim.hydrodynamics.radiation import CumminsSolver
from marine_sat_sim.hydrodynamics.verification import verify_regular, verify_long_spectrum, verify_convergence, THRESHOLDS
from marine_sat_sim.environment.waves.jonswap import JONSWAP, JONSWAPParameters
from marine_sat_sim.scenarios.hydrodynamic_demo import HydrodynamicDemo
from marine_sat_sim.core.simulation_engine import SimulationEngine
from marine_sat_sim.data.moving_base_report import write_csv, metrics, baseline_hashes
from marine_sat_sim.data.hydrodynamic_plots import make_plots

FOLDER = Path('outputs/hydrodynamic_seakeeping_demo')


def write_json(name, value):
    (FOLDER/name).write_text(json.dumps(value, indent=2, allow_nan=False), encoding='utf-8')


def run(verification_only=False):
    FOLDER.mkdir(parents=True, exist_ok=True)
    baseline_path = FOLDER/'baseline_hashes.json'
    before = json.loads(baseline_path.read_text(encoding='utf-8')) if baseline_path.exists() else {
        name: baseline_hashes(Path('outputs')/name) for name in ('synthetic_integration_demo', 'moving_base_demo')}
    if not baseline_path.exists(): write_json('baseline_hashes.json', before)
    write_json('acceptance.json', {'status': 'IN_PROGRESS', 'passed': False})
    write_json('predeclared_thresholds.json', THRESHOLDS)
    dataset = oscillator_fixture()
    save_npz(dataset, FOLDER/'synthetic_oscillators.npz')
    write_json('hydrodynamic_dataset_summary.json', dataset.summary())
    print('Regular wave verification...', flush=True)
    regular = verify_regular(dataset); write_json('frequency_time_validation.json', regular)
    print('2048 s spectral/time RMS verification...', flush=True)
    statistical = verify_long_spectrum(dataset); write_json('spectral_time_validation.json', statistical)
    print('60 s dt/dt2/dt4 convergence...', flush=True)
    convergence = verify_convergence(dataset); write_json('convergence.json', convergence)
    if not all(item['passed'] for item in (regular, statistical, convergence)):
        write_json('acceptance.json', dict(status='FAILED_NUMERICAL_GATE', passed=False,
            regular=regular['passed'], spectral=statistical['passed'], convergence=convergence['passed']))
        raise RuntimeError('Predeclared numerical gate failed; thresholds unchanged')
    if verification_only:
        print('Numerical gates passed; full antenna/output gates not run.', flush=True)
        return
    sweep = []
    moderate = None
    for name, hs, tp in [('light', .3, 5.), ('moderate', 1., 7.), ('rougher', 2., 9.)]:
        print(f'20 s {name} hydro -> moving-base antenna at 2 ms...', flush=True)
        wave = JONSWAP(JONSWAPParameters(hs_m=hs, tp_s=tp, bins=128, seed=42))
        tr = CumminsSolver(dataset, .02, 12).run(excitation(dataset, wave, np.arange(1001)*.02))
        scenario = HydrodynamicDemo(dataset, wave, tr)
        rows = SimulationEngine(.002, 20).run(scenario)
        write_csv(FOLDER/f'{name}_results.csv', rows)
        result = dict(name=name, hs_m=hs, tp_s=tp, duration_s=20, metrics=metrics(rows),
            scenario_parameter_source='synthetic', interpretation='finite record including startup, not stationary response statistics',
            profile=tr.profile)
        for key in ['vessel_roll_rad', 'vessel_pitch_rad', 'vessel_heave_m']:
            result['metrics'][key+'_rms'] = float(np.sqrt(np.mean([r[key]**2 for r in rows])))
        result['metrics']['mount_acceleration_vector_rms_m_s2'] = float(np.sqrt(np.mean([
            sum(r[f'mount_accel_{axis}_m_s2']**2 for axis in 'xyz') for r in rows])))
        result['maximum_abs_euler_rad'] = float(np.max(abs(tr.displacement[:,3:])))
        sweep.append(result)
        write_json('sea_state_sweep.json', sweep)
        if name == 'moderate': moderate = wave, tr, scenario, rows
    wave, tr, scenario, rows = moderate
    write_csv(FOLDER/'results.csv', rows)
    frequencies = np.linspace(.2, 4, 191)
    rao_rows = []
    for heading in dataset.heading_rad:
        for omega in frequencies:
            response, condition = rao(dataset, omega, heading)
            for j in range(6):
                rao_rows.append(dict(frequency_rad_s=omega, heading_rad=heading, dof_index=j,
                    real=response[j].real, imag=response[j].imag, magnitude=abs(response[j]),
                    phase_rad=np.angle(response[j]), condition_number=condition))
    write_csv(FOLDER/'rao_results.csv', rao_rows)
    spectral = spectral_response(dataset, wave)
    spectral_rows = [dict(frequency_rad_s=w, dof_index=j, response_density=spectral['spectrum'][k,j],
        wave_density_m2_s=wave.spectrum[k]) for k,w in enumerate(wave.omega) for j in range(6)]
    write_csv(FOLDER/'spectral_response.csv', spectral_rows)
    write_json('spectral_moments.json', {key: spectral[key].tolist() for key in
        ['moments','rms','significant_amplitude','significant_double_amplitude']})
    write_csv(FOLDER/'wave_components.csv', [dict(wave_frequency_rad_s=w, encounter_frequency_rad_s=w,
        amplitude_m=wave.amplitudes[k], phase_rad=wave.phases[k], integration_weight_rad_s=wave.weights[k],
        propagation_heading_rad=0.) for k,w in enumerate(wave.omega)])
    config = scenario.configuration()
    suffixes = [('_rad_s2','rad/s2'),('_rad_s','rad/s'),('_m_s2','m/s2'),('_m_s','m/s'),
        ('_kg_m2','kg m2'),('_rad','rad'),('_deg','deg'),('_mps','m/s'),('_Nm','N m'),('_A','A'),
        ('_V','V'),('_W','W'),('_N','N'),('_J','J'),('_m','m'),('_s','s')]
    units = {key: ('bool' if isinstance(value,bool) else 'rad' if key.endswith('_measurement') else
        next((unit for suffix,unit in suffixes if key.endswith(suffix)), None)) for key,value in rows[0].items()}
    if None in units.values(): raise ValueError('Missing log units')
    write_json('metadata.json', dict(model_version='0.3.0', status='SYNTHETIC / SOFTWARE VERIFIED / PHYSICAL VALIDATION PENDING',
        fidelity_level=3, provenance_badge='SYNTHETIC / SOFTWARE VERIFIED',
        configuration=config, configuration_sha256=hashlib.sha256(json.dumps(config,sort_keys=True).encode()).hexdigest(),
        duration_s=20, hydro_dt_s=.02, antenna_dt_s=.002, controller_sensor_dt_s=.01, number_of_samples=len(rows),
        python=platform.python_version(), dependencies={p:importlib.metadata.version(p) for p in ['numpy','scipy','pydantic','matplotlib']},
        column_units=units, frames=dict(vessel_pose='equilibrium NED / Euler; zero heading', vessel_velocity='body',
            wave_radiation_restoring='generalized equilibrium frame at dataset reference', mount_acceleration='mount',
            base_disturbance_torque='joint generalized', motor='motor shaft'),
        radiation_restoring_sign='logged as applied RHS loads (negative resisting terms)',
        frequency_columns='peak 2pi/Tp only; all irregular-sea components in wave_components.csv',
        reference_point_policy='dataset origin equals body origin; no implicit shift',
        finite_band_kernel=dict(max_frequency_rad_s=80, frequency_step_rad_s=.02, cutoff_s=12, tail_policy='zero B beyond band'),
        numerical_gates=dict(regular=regular['passed'], spectral=statistical['passed'], convergence=convergence['passed']),
        performance=tr.profile, sea_states=sweep,
        baseline_hashes_before=before,
        limitations=['Mathematical oscillators, not hull coefficients; no physical prediction',
            'Linear small motion; demo interprets rotational coordinates as Euler angles',
            'Zero speed, long-crested single heading in Cummins antenna demo',
            'Finite-band/time-cutoff radiation; no A/B causality reconstruction for arbitrary imported data',
            '20 s sweep includes transients; independent 2048 s run verifies stationary RMS',
            'One-way coupling; no antenna reaction applied to hydrodynamics',
            'Inherited synthetic motor/mount/PID/sensors; no tuning or physical calibration']))
    print('Generating 17 headless validation plots...', flush=True)
    make_plots(FOLDER, dataset, wave, tr, rows, spectral, sweep)
    after = {name: baseline_hashes(Path('outputs')/name) for name in before}
    write_json('baseline_preservation.json', dict(passed=before==after, before=before, after=after))
    if before != after: raise RuntimeError('Old output changed')
    write_json('acceptance.json', dict(status='NUMERICAL_AND_OUTPUT_GATES_PASSED; FULL_TEST_SUITE_GATE_PENDING', passed=False,
        regular=True, spectral=True, convergence=True, old_outputs_preserved=True, sea_cases=3,
        plots=len(list(FOLDER.glob('*.png'))), finalization='run examples/verify_hydrodynamic_outputs.py after pytest coverage'))
    print('Demo complete; finalize acceptance after full pytest.', flush=True)


if __name__ == '__main__':
    parser = argparse.ArgumentParser(); parser.add_argument('--verification-only', action='store_true')
    run(parser.parse_args().verification_only)
