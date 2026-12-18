"""v0.2 output writer/comparison; v0.1 files are read-only and hash-checked."""
import csv
import hashlib
import json
import platform
from pathlib import Path
import numpy as np

def baseline_hashes(folder: Path) -> dict[str,str]:
    """SHA256 of every retained baseline artifact."""
    return {p.name:hashlib.sha256(p.read_bytes()).hexdigest() for p in sorted(folder.iterdir()) if p.is_file()}

def read_rows(path: Path) -> list[dict]:
    """Read numeric/bool simulation CSV, refusing missing baseline."""
    with path.open(encoding='utf-8',newline='') as stream:
        return [{k:(v=='True' if v in ('True','False') else float(v)) for k,v in row.items()}
                for row in csv.DictReader(stream)]

def metrics(rows: list[dict],legacy: bool=False) -> dict:
    """Uniform-sample RMS/absolute peak including startup; saturation per axis/sample."""
    def values(name): return np.array([r[name] for r in rows],dtype=float)
    result=dict(rms_pointing_error_deg=float(np.sqrt(np.mean(values('pointing_error_deg')**2))),
                peak_pointing_error_deg=float(np.max(values('pointing_error_deg'))))
    for name in ('az','el'):
        current=values(name+'_motor_current_A'); torque=values(name+'_motor_torque_Nm')
        hit=values(name+'_limit_hit').astype(bool)
        result.update({name+'_rms_current_A':float(np.sqrt(np.mean(current**2))),
            name+'_peak_current_A':float(np.max(np.abs(current))),
            name+'_rms_torque_Nm':float(np.sqrt(np.mean(torque**2))),
            name+'_voltage_saturation_fraction':float(np.mean(np.abs(values(name+'_motor_voltage_V'))>=24-1e-10)),
            name+'_current_limit_fraction':0.0 if legacy else float(np.mean(values(name+'_current_limit_active'))),
            name+'_mechanical_limit_hits':int(np.sum(hit & ~np.r_[False,hit[:-1]])),
            name+'_mechanical_limit_samples':int(hit.sum())})
    return result

def write_csv(path: Path,rows: list[dict]) -> None:
    """Reject invalid outputs before writing CSV."""
    if not rows or not all(np.isfinite(float(v)) for row in rows for v in row.values()):
        raise ValueError('Invalid rows')
    path.parent.mkdir(parents=True,exist_ok=True)
    with path.open('w',encoding='utf-8',newline='') as stream:
        writer=csv.DictWriter(stream,fieldnames=rows[0].keys()); writer.writeheader(); writer.writerows(rows)

def write_report(folder: Path,rows: list[dict],scenario,duration: float,baseline: Path,hashes: dict) -> dict:
    """Write only in new output directory; comparable fixture differences enumerated."""
    if folder.resolve()==baseline.resolve() or baseline.resolve() in folder.resolve().parents:
        raise ValueError('Cannot write inside v0.1 baseline directory')
    folder.mkdir(parents=True,exist_ok=True)
    config=scenario.configuration()
    suffixes=[('_rad_s2','rad/s²'),('_rad_s','rad/s'),('_m_s2','m/s²'),('_kg_m2','kg m²'),
              ('_rad','rad'),('_deg','deg'),('_mps','m/s'),('_Nm','N m'),('_A','A'),('_V','V'),('_W','W'),('_N','N'),('_J','J'),('_m','m'),('_s','s')]
    units={k:('bool' if isinstance(v,bool) else 'rad' if k.endswith('_measurement') else
              next((u for suffix,u in suffixes if k.endswith(suffix)),None)) for k,v in rows[0].items()}
    if None in units.values():
        raise ValueError('Unspecified column units')
    metadata=dict(model_version='0.2.0',scenario_name='moving_base_demo',status='synthetic / physical validation pending',
        coupling_mode=config['coupling_mode'],moving_base_enabled=config['moving_base_enabled'],
        reaction_coupling=config['reaction_coupling'],gravity_model=config['gravity_model'],
        wind_load_model=config['wind_load_model'],rigid_body_parameter_source='synthetic',
        duration_s=duration,time_step_s=scenario.dt_s,number_of_samples=len(rows),python=platform.python_version(),
        random_seeds=dict(waves=42,imu=101,encoder_az=102,encoder_el=103,current_az=104,current_el=105),
        configuration=config,configuration_sha256=hashlib.sha256(json.dumps(config,sort_keys=True).encode()).hexdigest(),
        column_units=units,frames=dict(mount_acceleration='mount',base_gravity_wind_torque='joint generalized RHS',
        reaction='ship body at CG; assembly on vessel',joint_required_torque='generalized drive including rotor inertia',
        mechanical_energy='inertial kinetic plus mount-relative gravitational potential; NOT conserved on moving base'),
        limits_note='Current derivative barrier and speed voltage governor; bus-limited authority, no state clipping',
        baseline_hashes_before=hashes,metrics=metrics(rows))
    write_csv(folder/'results.csv',rows)
    (folder/'metadata.json').write_text(json.dumps(metadata,indent=2,allow_nan=False),encoding='utf-8')
    old=read_rows(baseline/'results.csv')
    if len(old)!=len(rows) or not np.allclose([r['time_s'] for r in old],[r['time_s'] for r in rows],atol=1e-12,rtol=0):
        comparison=dict(status='not_comparable_time_grid',reason='Run default 60 s / 2 ms for v0.1 comparison')
    else:
        comparison=dict(status='comparison_not_improvement',v0_1=metrics(old,True),v0_2=metrics(rows),
            unchanged=['vessel','environment definition','PID gains','sensor seeds and rates','initial angles'],
            changed=['rigid-body geometry/inertias replace scalar load inertias','moving-base coupling','gravity',
                     'orientation-dependent application-point wind','optional voltage limit policies'],
            causal_note='v0.1 vs v0.2 is NOT an isolated base-only experiment; see base_on_off.json',
            legacy_current_limit='disabled in v0.1; fraction zero by configuration',
            baseline_hashes_before=hashes,baseline_hashes_after=baseline_hashes(baseline),
            baseline_preserved=hashes==baseline_hashes(baseline))
    (folder/'comparison_with_v0_1.json').write_text(json.dumps(comparison,indent=2),encoding='utf-8')
    if baseline_hashes(baseline)!=hashes:
        raise RuntimeError('Baseline changed')
    return metadata
