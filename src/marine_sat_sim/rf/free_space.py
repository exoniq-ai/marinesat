"""Analytical free-space primitive; unknown link terms are not invented.

Spherical spreading in far-field free space: L=(4*pi*d*f/c)^2.
ITU-R P.525: https://www.itu.int/rec/R-REC-P.525/en
Not an atmospheric, rain, blockage, polarization or antenna-pattern model.
"""
import math

SPEED_OF_LIGHT_M_S = 299792458.


def wavelength_m(frequency_hz):
    if not math.isfinite(frequency_hz) or frequency_hz <= 0:
        raise ValueError('Positive finite frequency required')
    return SPEED_OF_LIGHT_M_S / frequency_hz


def free_space_loss_db(distance_m, frequency_hz):
    if not all(math.isfinite(v) and v>0 for v in (distance_m,frequency_hz)):
        raise ValueError('Positive finite distance and frequency required')
    return 20*(math.log10(4*math.pi)+math.log10(distance_m)+math.log10(frequency_hz)-math.log10(SPEED_OF_LIGHT_M_S))


def received_power_reference(distance_m, frequency_hz, *, eirp_dbw=None,
                             receive_gain_dbi=None, pointing_loss_db=None):
    """Pointing loss must be supplied from a separately justified pattern model.

    Never infer an antenna beamwidth or radiation pattern from dish diameter.
    This result excludes additional real-world losses and is not link closure.
    """
    fspl=free_space_loss_db(distance_m,frequency_hz)
    inputs=dict(eirp_dbw=eirp_dbw,receive_gain_dbi=receive_gain_dbi,pointing_loss_db=pointing_loss_db)
    for key,value in inputs.items():
        if value is not None and not math.isfinite(value):raise ValueError('Nonfinite '+key)
    if pointing_loss_db is not None and pointing_loss_db<0:raise ValueError('Pointing loss must be nonnegative')
    missing=[key for key,value in inputs.items() if value is None]
    return dict(status='UNKNOWN_REQUIRED_INPUT' if missing else 'IDEALIZED_FREE_SPACE_ONLY',
        free_space_loss_db=fspl,received_power_dbw=None if missing else eirp_dbw+receive_gain_dbi-fspl-pointing_loss_db,
        missing=missing,not_modeled=['atmospheric_absorption','rain','blockage','polarization_mismatch',
            'radome_loss','receiver_noise','interference','link_availability'],link_closed=None)


def analytical_rf(range_m, frequency_hz=None, *, pointing_error_rad=None, pattern=None):
    """Pointing loss is UNKNOWN unless a pattern model is supplied. Diameter is not a pattern."""
    not_modeled = ['rain_attenuation','atmospheric_loss','polarization_loss','eirp','g_over_t',
                   'beam_service_margin']
    unknown = {key: 'NOT_MODELED' for key in not_modeled}
    if frequency_hz is None:
        return dict(status='UNKNOWN_CARRIER_FREQUENCY', frequency_hz=None, wavelength_m=None,
            range_m=range_m, free_space_loss_db=None, pointing_loss_db=None,
            pointing_loss_status='UNKNOWN', pointing_error_rad=pointing_error_rad, **unknown)
    result = dict(status='ANALYTICAL_FREE_SPACE', frequency_hz=frequency_hz,
        wavelength_m=wavelength_m(frequency_hz), range_m=range_m,
        free_space_loss_db=free_space_loss_db(range_m, frequency_hz),
        pointing_error_rad=pointing_error_rad, **unknown)
    if pattern is None:
        result['pointing_loss_db'] = None
        result['pointing_loss_status'] = 'UNKNOWN'
        return result
    loss = pattern(pointing_error_rad)
    if not math.isfinite(loss) or loss < 0:
        raise ValueError('Pattern pointing loss must be a nonnegative finite value')
    result['pointing_loss_db'] = loss
    result['pointing_loss_status'] = 'PATTERN_MODEL'
    return result
