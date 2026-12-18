"""Master audit A6-03 / A6-04: servo loops follow recorded axis rates in HydrodynamicDemo-shaped rows
(no *_rate_rad_s channels) through the documented fallbacks, and water ambience follows the run's Hs.
Pure functions only (no Qt)."""
import math

from marine_sat_sim.application.engineering_audio import (
    axis_rate, telemetry_targets, engineering_settings, servo_mix, SERVO_DEADBAND_RAD_S, DEFAULT_GEAR_RATIO)

SETTINGS = engineering_settings({})


def hydro_row(t, az_motor_speed=3.0, el_motor_speed=0.0, az=0.3, el=0.6):
    """Row shaped like scenarios/scenario.py + motors/dc_motor.py output: motor channels, axis angles, no axis rates."""
    row = dict(time_s=t, vessel_roll_rad=.01, vessel_pitch_rad=.0, vessel_heave_m=.1, antenna_azimuth_rad=az, antenna_elevation_rad=el,
               pointing_error_deg=.05)
    for name, speed in (('az', az_motor_speed), ('el', el_motor_speed)):
        row.update({f'{name}_motor_current_A': .4, f'{name}_motor_voltage_V': 3., f'{name}_motor_torque_Nm': .1, f'{name}_motor_speed_rad_s': speed})
    return row


def test_recorded_axis_rate_channel_still_wins():
    row = dict(hydro_row(1.), antenna_azimuth_rate_rad_s=.2)
    assert axis_rate(row, 'az') == .2
    assert axis_rate(row, 'el', gear_ratio=10.) == 0.          # el motor speed 0 -> 0


def test_motor_speed_over_gear_ratio_fallback_for_hydrodynamic_rows():
    row = hydro_row(1., az_motor_speed=3.0)
    assert math.isclose(axis_rate(row, 'az'), 3.0/DEFAULT_GEAR_RATIO)
    assert math.isclose(axis_rate(row, 'az', gear_ratio=15.), 3.0/15.)
    assert axis_rate(row, 'az', gear_ratio=0.) == 3.0/DEFAULT_GEAR_RATIO      # invalid ratio -> fixture default, never /0
    targets = telemetry_targets(row, SETTINGS, True, gear_ratios={'az': 10., 'el': 10.})
    assert targets['servo_az_low'] + targets['servo_az_high'] > 0.            # audible: 0.3 rad/s >> deadband
    assert targets['servo_el_low'] == targets['servo_el_high'] == 0.          # el motor at rest stays silent


def test_finite_difference_fallback_when_no_motor_speed_is_recorded():
    previous = dict(time_s=1.00, antenna_azimuth_rad=math.pi-.01, antenna_elevation_rad=.5)
    current = dict(time_s=1.01, antenna_azimuth_rad=-math.pi+.01, antenna_elevation_rad=.5+.002)
    assert math.isclose(axis_rate(current, 'az', previous), .02/.01, rel_tol=1e-9)  # shortest path across the wrap
    assert math.isclose(axis_rate(current, 'el', previous), .2, rel_tol=1e-9)
    assert axis_rate(current, 'az', None) == 0.                                # no previous row -> no invented rate
    assert axis_rate(current, 'az', dict(current)) == 0.                       # dt = 0 -> no division
    low, high = servo_mix(axis_rate(current, 'el', previous))
    assert low + high > 0 and .2 > SERVO_DEADBAND_RAD_S


def test_servo_targets_depend_on_recorded_rate_not_on_a_constant():
    slow = telemetry_targets(hydro_row(1., az_motor_speed=.1), SETTINGS, True)      # 0.01 rad/s: above deadband, mostly low loop
    fast = telemetry_targets(hydro_row(1., az_motor_speed=4.), SETTINGS, True)      # 0.4 rad/s: beyond SERVO_FULL -> high loop
    assert slow['servo_az_high'] < fast['servo_az_high']
    assert telemetry_targets(hydro_row(1.), SETTINGS, False)['servo_az_low'] == 0.  # not active -> silent


def test_water_ambience_follows_metadata_hs_not_a_row_key():
    row = hydro_row(2.)
    calm = telemetry_targets(row, SETTINGS, True, hs_m=.25)['ambience_water']
    rough = telemetry_targets(row, SETTINGS, True, hs_m=4.0)['ambience_water']
    unknown = telemetry_targets(row, SETTINGS, True)['ambience_water']
    assert calm < rough and calm > 0
    assert unknown != rough                                                    # no Hs -> documented neutral level, not HIGHEST
    legacy = telemetry_targets(dict(row, ocean_hs_m=4.0), SETTINGS, True)['ambience_water']
    assert math.isclose(legacy, rough)                                         # render-state rows with ocean_hs_m still work
