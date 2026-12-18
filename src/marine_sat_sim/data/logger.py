"""CSV and reproducibility manifest writer; no plant mutation."""
import csv
import hashlib
import json
import platform
from pathlib import Path
import importlib.metadata
import numpy as np
from marine_sat_sim import __version__
from marine_sat_sim.satellite.pointing import pointing_statistics

def write_results(folder: Path, rows: list[dict], scenario, duration: float) -> dict:
    """Persist time-aligned truth/measurement rows and complete synthetic configuration."""
    folder.mkdir(parents=True,exist_ok=True)
    with (folder/'results.csv').open('w',newline='',encoding='utf-8') as stream:
        writer = csv.DictWriter(stream,fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)
    config = scenario.configuration()
    units = {}
    for name in rows[0]:
        units[name] = ('bool' if isinstance(rows[0][name],bool) else
            'rad' if name.endswith('_measurement') else
            next((u for suffix,u in [('_rad_s','rad/s'),('_rad','rad'),('_deg','deg'),('_mps','m/s'),
                ('_Nm','N m'),('_A','A'),('_V','V'),('_W','W'),('_m','m'),('_s','s')] if name.endswith(suffix)), 'unknown'))
    metadata = dict(model_version=__version__,scenario_name='synthetic_integration_demo',
        status='synthetic / real-system validation pending',parameter_provenance='synthetic',
        random_seeds=dict(waves=42,imu=101,encoder_az=102,encoder_el=103,current_az=104,current_el=105),
        time_step_s=scenario.dt_s,simulation_duration_s=duration,number_of_samples=len(rows),
        solver='fixed-step RK4 with inelastic axis-stop projection',controller_period_s=0.01,
        sensor_period_s=0.01,initial_and_final_samples_included=True,
        python=platform.python_version(),dependencies={p:importlib.metadata.version(p) for p in ['numpy','scipy','pydantic','matplotlib']},
        configuration=config,configuration_sha256=hashlib.sha256(json.dumps(config,sort_keys=True).encode()).hexdigest(),
        column_units=units,column_frames=dict(ship='NED pose, body velocities',target='pedestal',antenna='pedestal',
            imu='body origin; approximate complementary tilt',motor='motor shaft'),
        limitations=['Independent harmonic excitation; no JONSWAP-to-load mapping',
            'No measured vessel/actuator calibration','Ideal heading and geodetic aiding',
            'Independent balanced axes: base inertial torque and reaction on ship omitted',
            'No RF outputs; no active current/speed limiter in demo','Lossless rigid gears; smoothed Coulomb friction',
            'Small-displacement hydrostatic potential; Euler singularity rejected'],
        jonswap=dict(m0_m2=scenario.waves.m0,hs_spectral_m=scenario.waves.hs_estimated,
            hs_finite_record_m=4*float(np.std([r['wave_elevation_m'] for r in rows]))),
        pointing=pointing_statistics([r['pointing_error_rad'] for r in rows]))
    (folder/'metadata.json').write_text(json.dumps(metadata,indent=2,allow_nan=False),encoding='utf-8')
    return metadata
