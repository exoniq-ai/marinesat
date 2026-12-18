"""ADVANCED ENGINEERING MODE run identity (DESIGN §5.2, T9): the advanced fingerprint changes on every scientific input
(motors, gear, ratio, drive model / integrator / numerics, controller, estimator, encoder, sensor seed, wind, sea, manoeuvre,
target), is invariant to presentation-only keys, and old metadata without model_mode reads as HISTORICAL."""
import math
from marine_sat_sim.drive_design import experiment as ex
from marine_sat_sim.advanced.mode import resolve
from marine_sat_sim.advanced.drivetrain import apply_advanced
from marine_sat_sim.advanced.fingerprint import advanced_identity, model_mode, scrub, payload
from marine_sat_sim.parametric.models import digest

D = math.radians
RE40, KBMS = 'manufacturer.maxon.148877', 'reference.kollmorgen.kbms-35x01-a'
BASE_AXIS = dict(motor=dict(record_id=RE40), gear=dict(record_id='manufacturer.maxon.203115'))
BASE = dict(az=BASE_AXIS, el=BASE_AXIS)
SCEN = dict(sea='MODERATE', wind_speed=6., wind_from_deg=45., maneuver=None, duration_s=.1)


def _fp(adv=BASE, mutate=None, display=None, **scen):
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.engineering.importer import import_project
    s = dict(SCEN, **scen)
    p = ex.project_for_spec(ex.scenario_spec(s['sea'], s['wind_speed'], s['wind_from_deg'], s['maneuver'], s['duration_s'],
                                             s.get('satellite_longitude_deg')))
    if display:
        p.display = dict(p.display, **display)
    sc = build_scenario(p); r = resolve(adv, p.dt_s); apply_advanced(sc, r, p.dt_s)
    if mutate:
        mutate(sc)
    return advanced_identity(import_project(p), sc, r)['fingerprint']


def _axis(**kw):
    return dict(BASE_AXIS, **kw)


def test_T9_fingerprint_changes_on_every_scientific_input():
    base = _fp()
    variants = {
        'az motor': dict(BASE, az=_axis(motor=dict(record_id='manufacturer.maxon.148867'))),
        'el motor': dict(BASE, el=dict(motor=dict(record_id=KBMS), drive=dict(supply_line_line_rms_V=480.))),
        'gear': dict(BASE, az=_axis(gear=dict(record_id='reference.neugart.ple080-i-10'))),
        'ratio override': dict(BASE, az=_axis(gear=dict(record_id='manufacturer.maxon.203115', ratio=13., ratio_reason='test'))),
        'bus voltage': dict(BASE, az=_axis(drive=dict(bus_voltage_V=36.))),
        'motor override': dict(BASE, az=_axis(motor=dict(record_id=RE40, overrides=dict(B=dict(value=0., reason='test'))))),
        'numerics SUBSTEP (drive model + integrator + engine)': dict(BASE, numerics=dict(integrator='SUBSTEP')),
        'numerics substeps': dict(BASE, numerics=dict(substeps=2)),
        'controller gains': dict(BASE, az=_axis(controller=dict(gains=dict(kp=10., ki=1., kd=.1, lower=-48., upper=48.)))),
        'controller kind': dict(BASE, az=_axis(controller=dict(kind='TRAVEL_AWARE_PID', az_unwrap='TRAVEL_AWARE', stop_aware_anti_windup=True))),
        'estimator': dict(BASE, estimator=dict(kind='AIDED_CF')),
        'encoder record': dict(BASE, az=_axis(encoder=dict(record_id='reference.heidenhain.768295-03'))),
        'encoder option': dict(BASE, az=_axis(encoder=dict(record_id='reference.netzer-precision-p.ds-58-absolute-rotary-electric-encoder', resolution_bits=18))),
        'encoder mounting': dict(BASE, az=_axis(encoder=dict(mounting='MOTOR_SHAFT'))),
        'gear inertia switch': dict(BASE, az=_axis(gear=dict(record_id='reference.maxon.223081'))),
    }
    seen = {base}
    for name, adv in variants.items():
        fp = _fp(adv)
        assert fp not in seen, name
        seen.add(fp)
    def seed(sc):
        from marine_sat_sim.sensors.imu import IMU
        sc.imu = IMU(sc.imu.parameters.model_copy(update={'seed': sc.imu.parameters.seed+1}))
    scen_variants = dict(seed=dict(mutate=seed), wind=dict(wind_speed=20.), wind_dir=dict(wind_from_deg=90.), sea=dict(sea='ROUGH'),
                         maneuver=dict(maneuver=dict(type='COURSE CHANGE', initial_heading_rad=D(70.), target_heading_rad=D(110.), rate_rad_s=D(5.), start_s=.05)),
                         target=dict(satellite_longitude_deg=20.))
    for name, kw in scen_variants.items():
        fp = _fp(**kw)
        assert fp not in seen, name
        seen.add(fp)


def test_T9_fingerprint_is_reproducible_and_invariant_to_presentation_keys():
    a = _fp(); b = _fp()
    assert a == b
    assert _fp(display=dict(camera='Top', overlays=False)) == a
    cfg = dict(axes=[1, 2], camera=dict(a=1), nested=dict(visual_id='v', value=3.), overlays=[1])
    assert scrub(cfg) == dict(axes=[1, 2], nested=dict(value=3.))
    assert digest(scrub(dict(cfg, camera=dict(a=2)))) == digest(scrub(cfg))


def test_old_metadata_reads_as_historical():
    assert model_mode({'run_id': 'RUN-1', 'identities': {}}) == 'HISTORICAL'
    assert model_mode(None) == 'HISTORICAL'
    assert model_mode({'model_mode': 'ADVANCED ENGINEERING MODE'}) == 'ADVANCED ENGINEERING MODE'


def test_payload_records_solver_and_labels():
    from marine_sat_sim.application.service import build_scenario
    p = ex.project_for_spec(ex.scenario_spec('MODERATE', 6., 45., None, .1)); sc = build_scenario(p)
    r = resolve(BASE, p.dt_s); apply_advanced(sc, r, p.dt_s)
    pl = payload(None, sc, r, base_physics_identity='X')
    assert pl['solver'] == dict(dt_s=p.dt_s, hydro_dt_s=pl['solver']['hydro_dt_s'], engine='core', substeps=1, contract='advanced-numerics-v1')
    assert abs(pl['solver']['hydro_dt_s'] - .02) < 1e-12 and pl['base_physics_identity'] == 'X'
    assert pl['advanced']['axes']['az']['integrator'] == 'ETD1' and pl['hooks']['estimator'].startswith('HISTORICAL')
