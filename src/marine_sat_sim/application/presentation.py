"""Engineering display metadata; conversions never modify stored SI values."""
import math
import re

PROPERTY_NAMES = {
    'hs_m': 'Significant Wave Height (Hs)', 'tp_s': 'Peak Period (Tp)',
    'gamma': 'Peak Enhancement (γ)', 'bins': 'Spectral Components',
    'seed': 'Random Seed', 'direction_rad': 'Wave Heading',
    'omega_min': 'Minimum Angular Frequency', 'omega_max': 'Maximum Angular Frequency',
    'density': 'Water Density', 'depth': 'Water Depth', 'dt_s': 'Seakeeping Time Step',
    'cutoff_s': 'Memory Kernel Cutoff', 'CG': 'Centre of Gravity (NED)',
    'R': 'Motor Resistance (R)', 'L': 'Motor Inductance (L)',
    'Kt': 'Torque Constant (Kt)', 'Ke': 'Back-EMF Constant (Ke)',
    'J': 'Rotor Inertia (J)', 'B': 'Viscous Damping (B)',
    'Kp': 'Proportional Gain (Kp)', 'Ki': 'Integral Gain (Ki)', 'Kd': 'Derivative Gain (Kd)',
    'longitude_deg': 'GEO Longitude', 'mass_diagonal': 'Mass Matrix Diagonal',
    'inertia_diagonal': 'Inertia Matrix Diagonal', 'sample_time': 'Sample Period',
}
PROPERTY_HELP = {
    'hs_m': 'Significant wave height represented by the selected spectrum; corresponds approximately to the mean of the highest one-third of waves.',
    'tp_s': 'Wave period corresponding to the spectral peak.',
    'gamma': 'Enhancement of spectral density around the JONSWAP peak.',
    'seed': 'Repeatable random phase realization. Same configuration and seed reproduce the sea.',
    'direction_rad': 'Wave propagation heading in the NED horizontal plane. The current physics demo supports zero heading.',
    'R': 'Winding resistance of the synthetic DC motor fixture.',
}


def property_label(name):
    return PROPERTY_NAMES.get(name, name.replace('_', ' ').title())


def signal_label(key):
    text=re.sub(r'_(rad_s|rad|deg|Nm|m|A|V|s)$','',key).replace('_',' ')
    return re.sub(r'\b(az|el)\b',lambda match:match.group().upper(),text.capitalize(),flags=re.I)


def display_unit(unit):
    return {'rad':'deg','rad/s':'deg/s','N m':'N·m','ohm':'Ω'}.get(unit,unit)


def to_display(value, unit):
    return value*180/math.pi if unit in ('rad','rad/s') and isinstance(value,(int,float)) else value


def from_display(value, unit):
    return value*math.pi/180 if unit in ('rad','rad/s') and isinstance(value,(int,float)) else value


DISPLAY_DEFAULTS = dict(quality='MEDIUM', show_hud=True, shadows=True, foam=True, world_axes=False,
    body_axes=False, pedestal_axes=False, boresight_visible=True, target_visible=True,
    wave_direction=False, wind_direction=False, mount_visible=False, radome_visible=True,
    satellite_marker=True, visual_draft_offset_m=0., visual_waterline_y=0.,
    boot_stripe_band=0.38, visual_illustrated_speed_m_s=0.,
    render_backend='qt_quick_3d', particle_foam=True, wind_instrument=True, airflow_visible=False,
    ocean_life='NORMAL')


def display_settings(saved):
    """Ignore malformed/unknown display options from old files, not physics fields."""
    out=dict(DISPLAY_DEFAULTS)
    for key,default in out.items():
        value=saved.get(key,default)
        if key=='quality':out[key]=value if value in ('LOW','MEDIUM','HIGH') else default
        elif key in ('visual_draft_offset_m','visual_waterline_y'):
            try:
                offset=float(value)
            except (TypeError,ValueError):
                offset=default
            out[key]=offset if -3.<=offset<=3. else default
        elif key=='boot_stripe_band':
            try:
                band=float(value)
            except (TypeError,ValueError):
                band=default
            out[key]=band if 0.04<=band<=0.6 else default
        elif key=='visual_illustrated_speed_m_s':
            try:
                speed=float(value)
            except (TypeError,ValueError):
                speed=default
            out[key]=speed if 0.<=speed<=25. else default
        elif key=='render_backend':
            out[key]=value if value in ('qt_quick_3d',) else default
        elif key=='ocean_life':
            out[key]=str(value).upper() if str(value).upper() in ('OFF','LOW','NORMAL','HIGH') else default
        elif isinstance(value,bool):out[key]=value
    return out
