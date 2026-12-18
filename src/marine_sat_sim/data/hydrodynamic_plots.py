"""Headless scientific evidence, no GUI. Mixed units always identify each series."""
import matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
import numpy as np
from marine_sat_sim.hydrodynamics.response import rao
from marine_sat_sim.hydrodynamics.dataset import DOFS


def make_plots(folder, dataset, wave, tr, rows, spectral, sweep):
    plt.rcParams.update({'font.size': 9, 'figure.dpi': 120})
    t = np.array([r['time_s'] for r in rows])
    def save(fig, name):
        fig.suptitle('SYNTHETIC mathematical fixture — not a vessel prediction', fontsize=10)
        fig.tight_layout(rect=(0,0,1,.96)); fig.savefig(folder/name); plt.close(fig)
    def six(name, x, y, ylabel, xlabel='Angular frequency [rad/s]'):
        fig, axes = plt.subplots(3,2,figsize=(10,8))
        for j, ax in enumerate(axes.flat):
            ax.plot(x, y[:,j]); ax.set(title=DOFS[j], xlabel=xlabel, ylabel=ylabel[j] if isinstance(ylabel,list) else ylabel); ax.grid(alpha=.3)
        save(fig,name)
    def lines(name, keys, ylabel):
        fig, ax = plt.subplots(figsize=(9,4))
        for key in keys: ax.plot(t, [r[key] for r in rows], label=key)
        ax.set(xlabel='Time [s]', ylabel=ylabel); ax.legend(fontsize=7); ax.grid(alpha=.3); save(fig,name)
    fig, ax = plt.subplots(figsize=(8,4)); ax.plot(wave.omega,wave.spectrum)
    ax.set(xlabel='Angular frequency [rad/s]',ylabel='Wave density [m² s/rad]'); save(fig,'01_jonswap.png')
    mask = dataset.frequency_rad_s <= 4
    w = dataset.frequency_rad_s[mask]
    six('02_added_mass.png',w,np.diagonal(dataset.added_mass[mask],axis1=1,axis2=2),['kg']*3+['kg m²']*3)
    six('03_radiation_damping.png',w,np.diagonal(dataset.radiation_damping[mask],axis1=1,axis2=2),['kg/s']*3+['kg m²/s']*3)
    six('04_excitation_magnitude.png',w,abs(dataset.excitation_force_complex[0,mask]),['N/m']*3+['N m/m']*3)
    six('05_excitation_phase.png',w,np.angle(dataset.excitation_force_complex[0,mask]),'Phase [rad]')
    response = np.array([rao(dataset,x,0)[0] for x in w[1:]])
    six('06_rao_magnitude.png',w[1:],abs(response),['m/m']*3+['rad/m']*3)
    six('07_rao_phase.png',w[1:],np.angle(response),'Phase [rad]')
    six('08_response_spectra.png',wave.omega,spectral['spectrum'],['m² s/rad']*3+['rad² s/rad']*3)
    lines('09_wave_elevation.png',['wave_elevation_m'],'Elevation positive up [m]')
    six('10_wave_excitation.png',tr.time,tr.excitation,['N']*3+['N m']*3,'Time [s]')
    six('11_vessel_motion.png',tr.time,tr.displacement,['m']*3+['rad']*3,'Time [s]')
    fig, axes = plt.subplots(3,1,figsize=(9,7))
    for ax,j in zip(axes,[2,3,4]): ax.plot(tr.time,tr.displacement[:,j]); ax.set(xlabel='Time [s]',ylabel=f'{DOFS[j]} [{"m" if j<3 else "rad"}]')
    save(fig,'12_heave_roll_pitch.png')
    lines('13_mount_acceleration.png',[f'mount_accel_{a}_m_s2' for a in 'xyz'],'Acceleration [m/s²]')
    lines('14_base_disturbance_torque.png',[f'{a}_base_disturbance_torque_Nm' for a in ('az','el')],'Torque [N m]')
    lines('15_motor_current.png',[f'{a}_motor_current_A' for a in ('az','el')],'Electrical state current [A]')
    lines('16_pointing_error.png',['pointing_error_deg'],'Pointing error [deg]')
    fig, axes = plt.subplots(3,3,figsize=(12,9))
    keys = ['vessel_heave_m_rms','vessel_roll_rad_rms','vessel_pitch_rad_rms','mount_acceleration_vector_rms_m_s2',
        'az_rms_current_A','el_rms_current_A','rms_pointing_error_deg','az_peak_current_A','el_peak_current_A']
    for ax,key in zip(axes.flat,keys):
        ax.bar([s['name'] for s in sweep],[s['metrics'][key] for s in sweep]); ax.set_title(key,fontsize=8)
    save(fig,'17_sea_state_sweep.png')
