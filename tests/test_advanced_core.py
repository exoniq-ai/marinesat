"""ADVANCED ENGINEERING MODE infrastructure (DESIGN §7 T1, T2, T6, T7, T8, T12; CONTRACT hook wiring).

T1 HISTORICAL identity (mandatory): full row dicts compared bit-for-bit
  (a) headless, COURSE CHANGE + 20 m/s wind, no drive record;  (b) headless, KBMS drive_design record, MODERATE 20 m/s;
  (c) GUI-process path: SimulationController vs AdvancedSimulationController(advanced=None) -> results.csv byte-identical;
  (d) GUI-process path with AdvancedSpec() (every hook default): every historical column identical, extra columns are labels.
"""
import math
import tempfile
from pathlib import Path
import numpy as np
import pytest

from marine_sat_sim.drive_design import experiment as ex, apply as da
from marine_sat_sim.advanced.mode import AdvancedSpec, resolve, MODEL_MODE, ROW_CODES
from marine_sat_sim.advanced.runner import run_spec_advanced
from marine_sat_sim.advanced import drivetrain as dtm, runner as rnm, motor_models as mm

D = math.radians
COURSE = dict(type='COURSE CHANGE', initial_heading_rad=D(70.), target_heading_rad=D(110.), rate_rad_s=D(5.), start_s=.2)
KBMS = 'reference.kollmorgen.kbms-35x01-a'
RE40 = 'manufacturer.maxon.148877'
LABEL_KEYS = {'advanced_engineering_mode', 'az_fidelity_code', 'el_fidelity_code', 'az_integrator_code', 'el_integrator_code',
              'az_drive_model_code', 'el_drive_model_code'}


def _assert_historical_rows(hist, adv):
    assert len(hist) == len(adv)
    for h, a in zip(hist, adv):
        assert list(a)[:len(h)] == list(h)                       # same columns, same order
        assert set(a) - set(h) == LABEL_KEYS                    # extra columns are labels only
        assert {k: a[k] for k in h} == h                         # bit-for-bit values (== on floats is exact)
        assert a['advanced_engineering_mode'] is True


def test_T1a_headless_identity_course_change_and_20_mps_wind():
    spec = ex.scenario_spec('ROUGH', 20., 225., dict(COURSE), .6)
    hist, _ = ex.run_spec(spec)
    adv, _, meta = run_spec_advanced(spec, None, AdvancedSpec())
    _assert_historical_rows(hist, adv)
    assert meta['model_mode'] == MODEL_MODE and meta['advanced']['per_axis']['az']['integrator'] == 'RK4'
    assert hist[-1]['vessel_yaw_rad'] != hist[0]['vessel_yaw_rad']          # the course change acted


def test_T1b_headless_identity_with_drive_design_record():
    rec = da.design_record(KBMS, KBMS, 'reference.neugart.ple080-i-5', 1.25, None)
    spec = ex.scenario_spec('MODERATE', 20., 315., None, .5)
    hist, _ = ex.run_spec(spec, rec)
    adv, _, _ = run_spec_advanced(spec, rec, AdvancedSpec())
    _assert_historical_rows(hist, adv)
    adv2, _, _ = ex.run_spec_advanced(spec, rec, None)                    # thin re-export in drive_design/experiment.py
    _assert_historical_rows(hist, adv2)


def test_T1_explicit_historical_hooks_are_bit_exact():
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    spec = ex.scenario_spec('MODERATE', 20., 315., None, .3)
    p = ex.project_for_spec(spec); hist = SimulationEngine(p.dt_s, p.duration_s).run(build_scenario(p))
    sc = build_scenario(p); dtm.apply_advanced(sc, AdvancedSpec(), p.dt_s, hooks=dtm.HistoricalHooks())
    _assert_historical_rows(hist, SimulationEngine(p.dt_s, p.duration_s).run(sc))


def _run_controller(cls, config, root, **kw):
    """Spawned worker processes must not re-execute an unguarded test-runner script as __mp_main__: its __file__ is hidden
    from multiprocessing.spawn for the duration of the start (no effect under pytest)."""
    import sys
    main = sys.modules['__main__']; hidden = main.__dict__.pop('__file__', None)
    try:
        c = cls(root)
        c.start_configuration(config, **kw) if kw else c.start_configuration(config)
        c.thread.join(timeout=900)
    finally:
        if hidden is not None:
            main.__file__ = hidden
    assert c.state == 'COMPLETED', c.error
    return c


def _gui_config(duration):
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.engineering.importer import import_project
    p = new_project(); p.duration_s = duration; p.validate_project(True)
    return import_project(p)


def test_T1c_gui_process_path_byte_identical_and_T1d_default_spec():
    from marine_sat_sim.application.service import SimulationController
    from marine_sat_sim.advanced.runner import AdvancedSimulationController
    import csv
    config = _gui_config(.2)
    with tempfile.TemporaryDirectory() as root:
        a = _run_controller(SimulationController, config, Path(root)/'a')
        b = _run_controller(AdvancedSimulationController, config, Path(root)/'b')
        c = _run_controller(AdvancedSimulationController, config, Path(root)/'c', advanced=AdvancedSpec().model_dump(mode='json'))
        ra, rb = (x.run_folder/'results.csv' for x in (a, b))
        assert ra.read_bytes() == rb.read_bytes()
        assert 'model_mode' not in b.metadata and 'advanced' not in b.metadata.get('identities', {})
        rows_a = list(csv.DictReader(ra.open(encoding='utf-8'))); rows_c = list(csv.DictReader((c.run_folder/'results.csv').open(encoding='utf-8')))
        assert len(rows_a) == len(rows_c)
        for x, y in zip(rows_a, rows_c):
            assert {k: y[k] for k in x} == x and y['advanced_engineering_mode'] == 'True'
        assert c.metadata['model_mode'] == MODEL_MODE and 'advanced' in c.metadata['identities']
        assert c.metadata['configuration']['advanced_mode']['axes']['az']['integrator'] == 'RK4'
        manifest = (c.run_folder/'evidence_manifest.json').read_text(encoding='utf-8')
        assert c.metadata['identities']['advanced']['fingerprint'] in manifest       # sealed by the core seal_legacy_run


def test_T2_drift_guards_of_copied_core_functions():
    for name, sha in dtm.CORE_SOURCE_SHA256.items():
        assert sha is not None and dtm.source_sha256(name) == sha, f'core changed: re-sync advanced/drivetrain.py copy of {name}'
    for name, sha in rnm.RUNNER_CORE_SOURCE_SHA256.items():
        assert sha is not None and rnm.runner_source_sha256(name) == sha, f'core changed: re-sync advanced/runner.py copy of {name}'


# ------------------------------------------------------------------------------------------------ T6 / T7
def _built(spec_dict, maneuver=None, duration=.1):
    from marine_sat_sim.application.service import build_scenario
    p = ex.project_for_spec(ex.scenario_spec('MODERATE', 6., 45., maneuver, duration))
    before = build_scenario(p); after = build_scenario(p)
    dtm.apply_advanced(after, spec_dict, p.dt_s)
    return p, before, after


@pytest.mark.parametrize('maneuver', [None, dict(COURSE)])
def test_T6_per_axis_ratio_26_and_5(maneuver):
    spec = dict(az=dict(motor=dict(record_id=RE40), gear=dict(record_id='manufacturer.maxon.203119')),
                el=dict(motor=dict(record_id=KBMS), drive=dict(supply_line_line_rms_V=480.), gear=dict(record_id='reference.neugart.ple080-i-5')))
    p, before, sc = _built(spec, maneuver)
    assert tuple(sc.plant.ratios) == (26., 5.)
    assert sc.mechanism.bodies[4].coordinate_multiplier == 26. and sc.mechanism.bodies[5].coordinate_multiplier == 5.
    for j, n in enumerate((26., 5.)):
        assert sc.initial_state[14+3*j]/n == pytest.approx(before.initial_state[14+3*j]/before.axes[j].gearbox.ratio, rel=1e-14, abs=1e-15)
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    from marine_sat_sim.advanced.metrics import ratio_from_rows_per_axis
    rows = SimulationEngine(p.dt_s, p.duration_s).run(sc)
    r = ratio_from_rows_per_axis(rows)
    assert r['az'] == pytest.approx(26., rel=1e-9) and r['el'] == pytest.approx(5., rel=1e-9)


def test_T7_rotor_inertia_enters_the_mass_matrix_exactly():
    both = dict(motor=dict(record_id=KBMS), drive=dict(supply_line_line_rms_V=480.))
    _, before, sc = _built(dict(az=both, el=both))
    q = np.zeros(2); M0 = before.mechanism.mass_matrix(q); M1 = sc.mechanism.mass_matrix(q)
    J_old = np.asarray(before.mechanism.bodies[4].inertia_com_kg_m2)[2, 2]; J_old_el = np.asarray(before.mechanism.bodies[5].inertia_com_kg_m2)[1, 1]
    J = mm.adapt(KBMS).v('J'); N = before.axes[0].gearbox.ratio
    assert M1[1, 1]-M0[1, 1] == pytest.approx((J-J_old_el)*N**2, rel=1e-9)
    assert M1[0, 0]-M0[0, 0] == pytest.approx((J-J_old)*N**2 + (J-J_old_el)*dtm.TRANSVERSE_FRACTION, rel=1e-9)
    assert sc._advanced_binding['az']['J_transverse_kg_m2']['status'] == 'ASSUMED'
    # verified gear input inertia (maxon GP52 223081, 12 g cm²) is added; OFF removes it
    g_on = dict(az=dict(motor=dict(record_id=RE40), gear=dict(record_id='reference.maxon.223081')))
    g_off = dict(az=dict(motor=dict(record_id=RE40), gear=dict(record_id='reference.maxon.223081', inertia='OFF')))
    _, _, on = _built(g_on); _, _, off = _built(g_off)
    N = on.axes[0].gearbox.ratio
    dM = on.mechanism.mass_matrix(q)[0, 0]-off.mechanism.mass_matrix(q)[0, 0]
    assert dM == pytest.approx(12e-7*N**2, rel=1e-9)
    assert on._advanced_binding['az']['J_gear_input_kg_m2']['status'] == 'VERIFIED'


# ------------------------------------------------------------------------------------------------ T8 fidelity gates
def test_T8_fidelity_gates_and_bus_input():
    with pytest.raises(ValueError):
        resolve(dict(az=dict(motor=dict(record_id='reference.kollmorgen.akm2g-32e', fidelity='A'))), .002)
    with pytest.raises(ValueError):                           # LEVEL B needs an explicit torque controller
        resolve(dict(az=dict(motor=dict(record_id='reference.kollmorgen.akm2g-32e'))), .002)
    with pytest.raises(ValueError):                           # KBMS: bus is a USER input
        resolve(dict(az=dict(motor=dict(record_id=KBMS))), .002)
    r = resolve(dict(az=dict(motor=dict(record_id=KBMS), drive=dict(supply_line_line_rms_V=480.))), .002)
    vb = r.axes['az'].motor.values['V_bus']
    assert vb['status'] == 'DERIVED' and vb['value'] == pytest.approx(math.sqrt(3)*480.) and vb['inputs']['U_ll_rms_V']['status'] == 'USER INPUT'
    assert r.axes['az'].motor.values['R']['status'] == 'DERIVED' and r.axes['az'].motor.values['B']['status'] == 'ASSUMED'
    ec70 = 'reference.maxon.ec-45-flat-43-5-mm-brushless-70-w-24-v-w'
    with pytest.raises(ValueError):
        resolve(dict(az=dict(motor=dict(record_id=ec70, fidelity='A'))), .002)
    r = resolve(dict(az=dict(motor=dict(record_id=ec70))), .002)
    assert r.axes['az'].level == 'A-QS' and r.axes['az'].integrator == 'QS' and 'NOT modelled' in mm.LEVEL_TEXT['A-QS']
    with pytest.raises(ValueError):
        resolve(dict(az=dict(motor=dict(record_id=KBMS, fidelity='C'), drive=dict(supply_line_line_rms_V=480.))), .002)
    r = resolve(dict(az=dict(motor=dict(record_id=RE40))), .002)
    assert r.axes['az'].motor.values['V_bus']['status'] == 'ASSUMED' and r.axes['az'].motor.values['B']['status'] == 'DERIVED'
    assert r.axes['az'].integrator == 'ETD1' and r.axes['az'].drive_model == 'CURRENT_CLAMP'


def test_T8_encoder_options_and_noise_label():
    heid = resolve(dict(az=dict(encoder=dict(record_id='reference.heidenhain.768295-03'))), .002).axes['az'].encoder
    assert heid['counts'] == dict(heid['counts'], value=8192, status='VERIFIED')
    assert heid['noise_std_rad']['value'] == 0. and 'noise NOT MODELLED' in heid['noise_std_rad']['note']
    netzer = 'reference.netzer-precision-p.ds-58-absolute-rotary-electric-encoder'
    with pytest.raises(ValueError):
        resolve(dict(az=dict(encoder=dict(record_id=netzer))), .002)
    with pytest.raises(ValueError):
        resolve(dict(az=dict(encoder=dict(record_id=netzer, resolution_bits=23))), .002)
    assert resolve(dict(az=dict(encoder=dict(record_id=netzer, resolution_bits=20))), .002).axes['az'].encoder['counts']['value'] == 2**20
    aksim = 'reference.renishaw.aksim-2-off-axis-rotary-absolute-magneti'
    assert resolve(dict(el=dict(encoder=dict(record_id=aksim, resolution_bits=17))), .002).axes['el'].encoder['counts']['value'] == 2**17
    with pytest.raises(ValueError):
        resolve(dict(el=dict(encoder=dict(record_id=aksim, resolution_bits=21))), .002)
    with pytest.raises(ValueError):
        resolve(dict(el=dict(encoder=dict(record_id='manufacturer.renishaw.resolute'))), .002)
    with pytest.raises(ValueError):                           # a user noise value needs a reason
        resolve(dict(el=dict(encoder=dict(record_id='reference.heidenhain.768295-03', noise_std_rad=1e-5))), .002)


def test_encoder_mounting_motor_shaft_quantises_the_motor_angle():
    spec = dict(az=dict(encoder=dict(record_id='reference.heidenhain.768295-03', mounting='MOTOR_SHAFT')),
                el=dict(encoder=dict(record_id='reference.heidenhain.768295-03')))
    _, before, sc = _built(spec)
    N = sc.axes[0].gearbox.ratio; q = 2*math.pi/8192
    m = sc.encoders[0].sample(0., .3); e = sc.encoders[1].sample(0., .3)
    assert m.measured_value*N/q == pytest.approx(round(.3*N/q), abs=1e-9) and e.measured_value/q == pytest.approx(round(.3/q), abs=1e-9)
    assert sc.encoders[0].parameters.seed == before.encoders[0].parameters.seed


def test_level_a_qs_and_level_b_axes_execute_with_labels():
    from marine_sat_sim.advanced.mode import AxisControlSpec
    ec70 = 'reference.maxon.ec-45-flat-43-5-mm-brushless-70-w-24-v-w'; akm = 'reference.kollmorgen.akm2g-32e'
    T_peak = mm.adapt(akm).v('T_peak')
    # torque-output gains are TEST INPUTS (N m/rad at the motor torque command), not a design
    torque_ctrl = AxisControlSpec.model_validate(dict(gains=dict(kp=5., ki=0., kd=.5, lower=-T_peak, upper=T_peak)))
    spec = dict(az=dict(motor=dict(record_id=ec70)), el=dict(motor=dict(record_id=akm), controller=torque_ctrl.model_dump(mode='json')))
    p, _, sc = _built(spec, duration=.1)
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    rows = SimulationEngine(p.dt_s, p.duration_s).run(sc)
    last = rows[-1]
    C = ROW_CODES
    assert last['az_fidelity_code'] == C['fidelity']['A-QS'] and last['az_integrator_code'] == C['integrator']['QS']
    assert last['el_fidelity_code'] == C['fidelity']['B'] and last['el_integrator_code'] == C['integrator']['TORQUE']
    assert last['el_drive_model_code'] == C['drive_model']['TORQUE_SOURCE']
    assert 'NOT MODELLED' in sc.configuration()['advanced_mode']['unmodelled_channels']['el']
    assert abs(last['el_motor_torque_command_Nm']) <= T_peak and 'el_thermal_exceeded' in last
    assert all(abs(r['az_motor_current_A']) <= mm.adapt(ec70).v('I_cont')*(1+1e-12) for r in rows)
    assert sc.controllers[1].parameters.upper == T_peak


# ------------------------------------------------------------------------------------------------ hooks / T12 labels
class _Offset(dtm.HistoricalHooks):
    label = 'TEST OFFSET HOOK'

    def __init__(self):
        self.ticks = 0

    def command(self, k, target_k, measured_k, t):
        return target_k + (1e-3 if k == 1 else 0.)

    def after_tick(self, t, scenario):
        self.ticks += 1

    def columns(self, t):
        return dict(test_hook_ticks=float(self.ticks))


def test_hooks_are_called_once_per_control_tick_and_change_the_command():
    from marine_sat_sim.application.service import build_scenario
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    p = ex.project_for_spec(ex.scenario_spec('MODERATE', 6., 45., None, .1))
    hist = SimulationEngine(p.dt_s, p.duration_s).run(build_scenario(p))
    sc = build_scenario(p); hook = _Offset(); dtm.apply_advanced(sc, AdvancedSpec(), p.dt_s, hooks=hook)
    rows = SimulationEngine(p.dt_s, p.duration_s).run(sc)
    assert hook.ticks == len(range(0, len(rows), sc.sensor_ticks)) and rows[-1]['test_hook_ticks'] == hook.ticks
    assert sc._advanced_hooks.estimator_label == 'TEST OFFSET HOOK'
    assert rows[1]['el_motor_voltage_V'] != hist[1]['el_motor_voltage_V']


def test_T12_labels_rows_metadata_and_configuration():
    axis = dict(motor=dict(record_id=RE40), gear=dict(record_id='manufacturer.maxon.203115'))
    rows, _, meta = run_spec_advanced(ex.scenario_spec('MODERATE', 6., 45., None, .1), None, dict(az=axis, el=axis))
    assert all(r['advanced_engineering_mode'] is True and r['az_fidelity_code'] == ROW_CODES['fidelity']['A']
               and r['az_integrator_code'] == ROW_CODES['integrator']['ETD1'] for r in rows)
    assert all('az_speed_exceeded' in r for r in rows)
    assert meta['advanced']['per_axis']['el']['drive_model'] == 'CURRENT_CLAMP' and 'ETD1' in meta['solver']
    assert 'PROJECT-ONLY' in meta['advanced']['legacy_fingerprint_note'] and meta['identity']['payload_schema'] == 'marinesat.advanced-run.v1'
    assert meta['configuration']['model_mode'] == MODEL_MODE and meta['configuration']['advanced_mode']['axes']['az']['fidelity'] == 'A'
    assert meta['advanced']['estimator_label'].startswith('HISTORICAL') and meta['advanced']['controller_label'].startswith('HISTORICAL')


def test_refusals_fail_closed():
    from marine_sat_sim.application.service import build_scenario
    p = ex.project_for_spec(ex.scenario_spec('MODERATE', 6., 45., None, .1)); sc = build_scenario(p)
    dtm.apply_advanced(sc, AdvancedSpec(), p.dt_s)
    with pytest.raises(ValueError):                              # never stack two binders
        dtm.apply_advanced(sc, AdvancedSpec(), p.dt_s)
    with pytest.raises(ValueError):                              # ETD1 with the historical motor + core barrier
        resolve(dict(numerics=dict(integrator='ETD1')), p.dt_s)
    with pytest.raises(Exception):                               # unknown spec keys are refused
        resolve(dict(az=dict(motor=dict(record_id=RE40, magic=1))), p.dt_s)


def _numeric(v):
    return isinstance(v, (bool, np.bool_)) or (isinstance(v, (int, float, np.integer, np.floating)) and math.isfinite(float(v)))


@pytest.mark.parametrize('estimator,controller', [(None, None), ('AIDED_CF', 'TRAVEL_AWARE_PID')])
def test_rows_are_numeric_only_and_metadata_carries_the_labels(estimator, controller):
    """Every advanced row value is a finite int/float or a bool (text labels live in run metadata), including with
    Agent E's hooks active; metadata carries model_mode, per-axis fidelity/integrator/drive model, solver method and labels."""
    ax = lambda a: dict(motor=dict(record_id=RE40 if a == 'az' else 'reference.kollmorgen.akm2g-32e'),
                        gear=dict(record_id='manufacturer.maxon.203115'))
    T_peak = mm.adapt('reference.kollmorgen.akm2g-32e').v('T_peak')
    el = dict(ax('el'), controller=dict(gains=dict(kp=5., ki=0., kd=.5, lower=-T_peak, upper=T_peak)))   # TEST INPUT torque gains
    az = ax('az')
    if controller:
        az = dict(az, controller=dict(kind=controller, az_unwrap='TRAVEL_AWARE', stop_aware_anti_windup=True))
    spec = dict(az=az, el=el) | ({} if estimator is None else dict(estimator=dict(kind=estimator)))
    rows, _, meta = run_spec_advanced(ex.scenario_spec('MODERATE', 6., 45., None, .1), None, spec)
    bad = {(k, type(v).__name__) for r in rows for k, v in r.items() if not _numeric(v)}
    assert not bad, sorted(bad)[:10]
    adv = meta['advanced']
    assert meta['model_mode'] == MODEL_MODE and 'ETD1' in meta['solver'] and adv['solver_method'] == meta['solver']
    assert adv['labels'] == dict(az_fidelity='A', el_fidelity='B', az_integrator='ETD1', el_integrator='TORQUE',
                                 az_drive_model='CURRENT_CLAMP', el_drive_model='TORQUE_SOURCE')
    assert adv['row_codes'] == ROW_CODES and 'NOT MODELLED' in adv['unmodelled_channels']['el']
    assert isinstance(adv['estimator_label'], str) and isinstance(adv['controller_label'], str) and isinstance(adv['hook_labels'], dict)
    if estimator:
        assert adv['estimator_label'].startswith('AIDED_CF')
    if controller:
        assert 'TRAVEL_AWARE_PID' in adv['controller_label']
