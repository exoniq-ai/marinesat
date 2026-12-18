"""RUN MANIFEST — the single authoritative configuration record taken at RUN time. Qt-free and read-only.

HUD, DRIVE DESIGN, Inspector, telemetry, metadata and export read this record instead of re-deriving the configuration from the
project, which the user can edit after RUN. build() only reads the project: it never writes to the project, a scenario or a
physical value, and it never invents a default (an unknown field is None / 'UNKNOWN').

  build(project, *, end_time=None) -> RunManifest   configuration fields + manifest_id (+ provenance, outside the hash)
  finalize(manifest, info, *, run_folder=None)      manifest dict + 'run' block (run identities incl. effective_identity, resolved, inputs; outside the hash)
  write_sidecar(manifest, path) / read_sidecar(path)  JSON file; a missing or corrupt file reads as None -> NOT_RECORDED
  requirement_label(manifest), summary_line(manifest)  display text; None manifest -> NOT_RECORDED
  seal_result(record) / verified_result(record)     digest over run_id + manifest_id + result; a result that does not match reads NOT RECORDED
  diagnostic_label(manifest)                        the 'not a sensor' label of a recorded estimator, else None

REQUEST and WHAT RAN. drive.controller_gains is the REQUEST of build(), hashed with the configuration. What the solver bound is known only after
the run: run.resolved (finalize, outside the hash, manifest_id unchanged) holds per axis the gains, current limit, Kt, ratio and voltage of the run
metadata. The current limit is not in the locked core metadata: configuration.actuator_limits.current_limit_A keeps the scenario default after a
role override, so the limit comes from what the start path binds (ADVANCED resolved drive, else the design record's role override, else the motor the
record of the drive names: a Component Library run or a modified drive, else that default). A limit that cannot be read stays None = UNKNOWN: no value is
produced and nothing is called authoritative. When they differ, core_metadata_note says so and the manifest is the authority.

COMPONENT LIBRARY. build_library records what the library path runs: execute_parametric_run is the HISTORICAL path of config.components, whatever MODE and
DRIVE DESIGN record the project holds, so model_mode is HISTORICAL and no ADVANCED or record field is copied. The requirement is the open project's
(live display), never the one of the moment the library was opened.

RESULT DIGEST. Detects a hand-edited result, nothing more: it has no key, so whoever recomputes it can still forge a record.

manifest_id = parametric.models.digest over ID_FIELDS only, with every number as float, so a project saved and reloaded (duration
20 -> 20.0) keeps its id. display_keys and the 'run' block are outside the hash: the design record carries its APPLY time, and
re-applying the same design does not change the configuration.

OUTSIDE THE HASH, written at build() so an id never changes because of them:
  bound_drive     no record and values that are not the fixture's: what `drive.modified` names, with the values. drive_design.run_context.drive_of_run reads it,
                  so a run can be described after the project moved on. None = the fixture values, or a record names the drive. A record older than the
                  field does not have the key: its modified drive reads DRIVE NOT RECORDED, never the baseline.
  numerics        dt/τe per axis of a motor the historical RK4 cannot resolve at this dt (advanced/metrics). The run and its fingerprint stay as they are; only the
                  verdict changes (application/run_verdict: NOT EVALUATED). None = every axis resolved, or an axis ran its own ADVANCED motor integrator.
  conditions      run inputs with no field of their own in `environment` (all ocean parameters, heading, satellite, every experiment override, the overrides a
                  design record binds over): project_physics_digest covers them for the id, a file needs the values.
  provenance      application/provenance.current() at build(): software version (the one authority, marine_sat_sim.__version__), model / schema
                  versions, source tree sha256, runtime, the inconsistent locked version strings (G-050). A replay compares it with the running program
                  (provenance.replay_check). A record older than the field has no key: VERSION UNKNOWN (record predates provenance).
OUTSIDE THE HASH, written by finalize() in the 'run' block from the run metadata (never from the project after the run):
  resolved.<axis>.controller_law   the Controller Lab law the axis ran (request + resolved inputs record + status), None = no law (U8a)
  inputs          RUN_INPUTS_SCHEMA: sensor parameters and seeds, solver / integrator, heading, target and the wind object that ran (G-052)

ADVANCED WIND OVERRIDE (inside the hash, environment.wind, DESIGN §6): only when advanced_spec.wind is set, environment.wind adds effective_speed_m_s,
gust (model id, enabled, gain, seed, z, band, N), validity_class (key) and project_wind_ignored: numbers, booleans and enum keys only. Its prose (class
label, bound source, forward-speed note, gust model text, stress label) is conditions[WIND_LABELS_KEY], outside the hash: editing a label changes no
id. A record without an override hashes byte-identically as before; a stored record is never rebuilt, its own fields give its id. summary_line /
conditions_label show the speed that ran.
  drive_record_problem() compares what is outside the hash (the record copy, bound_drive) with the hashed `drive` block: a record that disagrees names no drive and vouches for no result.
  run_record_problem() adds the manifest_id: a record whose hashed fields no longer give its own id was edited.

ONE BINDING. build() reads the historical binding once (_binding: the design record, the axes ADVANCED selects, what a run without a record binds) and derives the
hashed `drive` block, bound_drive and numerics from that one object. The hashed block therefore states what the outside fields repeat: `modified` and
`current_limit_A` whenever a run without a record binds non-fixture parts, also beside an ADVANCED axis selection (the kept axes run those parts), and
`record_parts` when an ADVANCED selection runs beside a record. drive_record_problem compares the outside fields with exactly these hashed facts.

Sources are the ones the run start path binds (gui/main.py, application/service.py):
  model_mode      display['advanced_mode'], same reading as gui/advanced.stored (absent / unknown mode = HISTORICAL); the key is
                  repeated here because importing gui/ would load Qt
  requirement     display['pointing_requirement_deg'] only. The design record's own pointing_requirement_deg is a design-time
                  assumption, not the run criterion: it appears only as drive.design_assumption_deg and is removed from the
                  display_keys copy of the record
  drive           display['drive_design'] (role overrides), else the installed assembly / baseline fixture; ADVANCED per-axis
                  selections on top. source = ADVANCED only when an axis selects a motor or gear: a kept axis runs the
                  historical binding, so AdvancedSpec() still reports the baseline drive. source BASELINE = no record; when the values
                  that will run are not the fixture's, `modified` holds what is true (drive_design.apply.modified_drive) and every text shows it
  ratio           experiment_overrides['gearbox.ratio'], else the installed gearbox definition, else the graph gearbox
                  (service.py applies apply_components first, apply_system_overrides second)
  wind            wind component speed + experiment_overrides['scenario.wind_heading_rad'] (model 'toward' -> FROM degrees)
  project_physics_digest  digest of engineering.identity.project_physics_payload: every project-owned physics input, so inputs with
                  no field of their own here (satellite, gamma, PID overrides, installed components) still change the id

CONSTANTS: none physical. Every string below is a label or schema name.
"""
from __future__ import annotations

import hashlib
import json
import math
import numbers
import os
import uuid
from dataclasses import asdict, dataclass
from datetime import datetime, timedelta
from pathlib import Path
from types import SimpleNamespace

import numpy as np

from marine_sat_sim.advanced.fingerprint import LEGACY_NOTE, effective_identity
from marine_sat_sim.advanced.mode import AXES, AdvancedSpec, AdvancedWindSpec, resolve, wind_module
from marine_sat_sim.application import provenance as software_provenance
from marine_sat_sim.application.maneuvers import TYPES, split
from marine_sat_sim.application.sea_presets import classify
from marine_sat_sim.drive_design.apply import (BASELINE_MOTOR_DEFINITION, KEY as DRIVE_DESIGN_KEY, OVERRIDES_IGNORED, PID_OVERRIDDEN, binding_specs, ignored_overrides,
                                               modified_drive, role_overrides)
from marine_sat_sim.drive_design.products import BASELINE_GEARBOX, BASELINE_MOTOR
from marine_sat_sim.engineering.identity import project_physics_payload
from marine_sat_sim.parametric.models import digest
from marine_sat_sim.visualization.wind_instrument import wind_from_deg

SCHEMA = 'marinesat.run-manifest.v1'
SIDECAR_NAME = 'run_manifest.json'
NOT_RECORDED = 'NOT RECORDED'
RESEARCH_AID_LABEL = 'RESEARCH / SYNTHETIC AID'      # = the first words of advanced/sensor_aid.RESEARCH_LABEL (locked by tests/test_redteam1_b.py)
RESEARCH_AID_KINDS = ('SENSOR_AIDED_CF', 'REALISTIC_AIDED_EKF')   # estimators fed by simulated aid sensors (sensor_aid.py, realistic_aid.py)
NOT_DEFINED_LABEL = 'NOT DEFINED'
UNKNOWN = 'UNKNOWN'
HISTORICAL, ADVANCED = 'HISTORICAL', 'ADVANCED'
BASELINE, DRIVE_DESIGN, LIBRARY = 'BASELINE', 'DRIVE_DESIGN', 'LIBRARY'
DEFINED, NOT_DEFINED = 'DEFINED', 'NOT_DEFINED'
PROJECT_ONLY = 'PROJECT-ONLY'
REQUIREMENT_KEY = 'pointing_requirement_deg'
REQUIREMENT_DECIMALS = 6                      # = gui/drive_design.REQUIREMENT_MAX_DECIMALS (a display format, no physics)
ADVANCED_KEY = 'advanced_mode'                # = gui/advanced.KEY (locked by tests/test_run_manifest.py)
ID_FIELDS = ('schema', 'model_mode', 'requirement', 'drive', 'environment', 'advanced_spec', 'project_physics_digest')

REQUIREMENT_SOURCE = 'USER-DEFINED POINTING ERROR REQUIREMENT (project.display at run time; HUD / lock criterion)'
NO_REQUIREMENT_SOURCE = 'NOT DEFINED (no user pointing requirement at run time)'
BASELINE_LABEL = 'BASELINE / SYNTHETIC RESEARCH CONFIGURATION'
RECORD_CONTROLLER = 'DRIVE_DESIGN record (display.drive_design.controller)'
BASELINE_CONTROLLER = 'BASELINE fixture PID'
OVERRIDDEN_CONTROLLER = 'BASELINE fixture PID + experiment overrides (pid.*)'
ADVANCED_CONTROLLER = 'ADVANCED axis controller spec'
GAIN_KEYS = ('kp', 'ki', 'kd', 'lower', 'upper')    # the record fields drive_design.apply.role_overrides binds
REQUEST_LABEL = 'drive.controller_gains = REQUEST at build(); run.resolved = what the solver bound (authoritative)'
LIMIT_ADVANCED = 'ADVANCED resolved drive (advanced.resolved.axes.*.drive.I_lim)'
LIMIT_RECORD = 'DRIVE DESIGN role override (drive_design.apply.role_overrides)'
LIMIT_CORE = 'configuration.actuator_limits.current_limit_A'
LIMIT_DRIVE = 'motor of the recorded drive (drive.current_limit_A)'
_DRIVE_TEXT = {BASELINE: 'DRIVE BASELINE', DRIVE_DESIGN: 'DRIVE DESIGN', ADVANCED: 'DRIVE ADVANCED', LIBRARY: 'DRIVE LIBRARY'}
WIND_OVERRIDE_KEYS = ('effective_speed_m_s', 'gust', 'validity_class', 'project_wind_ignored')    # hashed: numbers, booleans and enum keys only
WIND_LABELS_KEY = 'wind_override_labels'      # conditions.<key>: the prose of a wind override, outside the hash
WIND_LABELS_NOTE = 'prose of the ADVANCED wind override (advanced/wind.py labels): outside the hash; environment.wind holds the numbers and keys'
WIND_OVERRIDE_LABEL = 'ADVANCED WIND OVERRIDE'
RUN_INPUTS_SCHEMA = 'marinesat.run-inputs.v1'
RUN_INPUTS_SOURCE = ('run metadata of this run: configuration = scenario.configuration() of the bound scenario, seeds, solver, dt_s, '
                     'advanced.resolved; never the project after the run')
HISTORICAL_INTEGRATOR_SOURCE = 'HISTORICAL path: core SimulationEngine (run metadata solver text)'


@dataclass(frozen=True)
class RunManifest:
    """Immutable record; nested values are private copies of the project's, and to_dict() hands out another copy."""
    manifest_id: str
    schema: str
    model_mode: str
    requirement: dict
    drive: dict
    environment: dict
    advanced_spec: dict | None
    project_physics_digest: str | None
    display_keys: dict
    bound_drive: dict | None = None
    numerics: dict | None = None
    conditions: dict | None = None
    provenance: dict | None = None

    def to_dict(self):
        return asdict(self)

    def to_json(self):
        return _dumps(self.to_dict())


# ------------------------------------------------------------------------------------------------ values
def _dumps(data, indent=None):
    return json.dumps(data, sort_keys=True, ensure_ascii=False, allow_nan=False, indent=indent)


def _json_safe(value):
    """Private JSON copy of a value; non-finite floats become None (strict JSON has no NaN)."""
    if isinstance(value, dict):
        return {str(k): _json_safe(v) for k, v in value.items()}
    if isinstance(value, (list, tuple)):
        return [_json_safe(v) for v in value]
    if isinstance(value, np.ndarray):
        return _json_safe(value.tolist())
    if isinstance(value, np.generic):
        return _json_safe(value.item())
    if hasattr(value, 'model_dump'):
        return _json_safe(value.model_dump(mode='json'))
    if isinstance(value, float) and not math.isfinite(value):
        return None
    if value is None or isinstance(value, (str, int, float)):
        return value
    return str(value)


def _number(value):
    """Finite float, else None. A bool is not a number."""
    if isinstance(value, (bool, np.bool_)) or not isinstance(value, numbers.Real):
        return None
    value = float(value)
    return value if math.isfinite(value) else None


def _positive(value):
    number = _number(value)
    return number if number is not None and number > 0 else None


def _floats(value):
    if isinstance(value, dict):
        return {k: _floats(v) for k, v in value.items()}
    if isinstance(value, list):
        return [_floats(v) for v in value]
    if isinstance(value, int) and not isinstance(value, bool):
        return float(value)
    return value


def _manifest_id(data):
    return digest(_floats({key: data[key] for key in ID_FIELDS}))


# ------------------------------------------------------------------------------------------------ project reads
def _parameters(components, kind):
    return next((c.parameters for c in components if c.type == kind), {})


def _stored_mode(display):
    """(mode, raw spec), read as gui/advanced.stored reads it: the mode the run start path executes."""
    raw = display.get(ADVANCED_KEY)
    if not isinstance(raw, dict):
        return HISTORICAL, None
    mode = raw.get('mode', HISTORICAL)
    return (mode if mode in (HISTORICAL, ADVANCED) else HISTORICAL), raw.get('spec')


def _advanced_spec(raw):
    """Normalised spec JSON. An invalid spec stays as stored: the run start refuses it, and the record must not hide why."""
    try:
        return AdvancedSpec.model_validate(raw if raw is not None else {}).model_dump(mode='json')
    except ValueError:
        return _json_safe(raw)


def _requirement(display):
    deg = _positive(display.get(REQUIREMENT_KEY))
    if deg is None:
        return dict(deg=None, status=NOT_DEFINED, source=NO_REQUIREMENT_SOURCE)
    return dict(deg=deg, status=DEFINED, source=REQUIREMENT_SOURCE)


def _installed_definition(project, components, kind):
    """Component definition the assembly installs for this graph role; None without project.engineering."""
    assembly = getattr(project, 'engineering', None)
    if assembly is None:
        return None
    instance = assembly.instances.get(next((c.id for c in components if c.type == kind), None))
    return None if instance is None else assembly.definitions.get(instance.definition_id)


def _shared_ratio(project, components, overrides):
    if 'gearbox.ratio' in overrides:
        return _number(overrides['gearbox.ratio'])
    definition = _installed_definition(project, components, 'gearbox')
    if definition is not None:
        return _number(definition.parameter_set.values().get('ratio'))
    return _number(_parameters(components, 'gearbox').get('ratio'))


def _historical_binding(project, components, overrides, record):
    """Drive of the historical path: source, label, per-axis motors, gearbox and controller source."""
    if record:
        return dict(source=DRIVE_DESIGN, label=record.get('label') or UNKNOWN, az=record.get('az_motor') or UNKNOWN,
                    el=record.get('el_motor') or UNKNOWN, gearbox=record.get('gearbox') or UNKNOWN, controller=RECORD_CONTROLLER)
    controller = OVERRIDDEN_CONTROLLER if any(k.startswith('pid.') for k in overrides) else BASELINE_CONTROLLER
    if getattr(project, 'engineering', None) is None:
        return dict(source=BASELINE, label=BASELINE_LABEL, az=BASELINE_MOTOR.id, el=BASELINE_MOTOR.id, gearbox=BASELINE_GEARBOX.id,
                    controller=controller)
    installed = {kind: getattr(_installed_definition(project, components, kind), 'id', None) or UNKNOWN
                 for kind in ('az_motor', 'el_motor', 'gearbox')}
    return dict(source=BASELINE, label=f"INSTALLED COMPONENTS · AZ {installed['az_motor']} · EL {installed['el_motor']} · {installed['gearbox']}",
                az=installed['az_motor'], el=installed['el_motor'], gearbox=installed['gearbox'], controller=controller)


def _resolved_gears(spec, dt_s):
    """Per-axis resolved gear blocks of advanced/mode.resolve; {} when the spec does not resolve (the run refuses it too)."""
    try:
        resolved = resolve(spec, dt_s)
    except (ValueError, KeyError, TypeError):
        return {}
    return {axis: resolved.axes[axis].gear for axis in AXES}


def _selection(spec, axis, field):
    block = spec.get(axis) if isinstance(spec, dict) else None
    selected = block.get(field) if isinstance(block, dict) else None
    return selected or None


def _advanced_axes(spec, dt_s, base, ratio):
    gears = _resolved_gears(spec, dt_s)
    axes = {}
    for axis in AXES:
        motor, gear = _selection(spec, axis, 'motor'), _selection(spec, axis, 'gear')
        entry = dict(motor=base[axis], gearbox=base['gearbox'], ratio=ratio,
                     controller=ADVANCED_CONTROLLER if _selection(spec, axis, 'controller') else base['controller'])
        if motor:
            entry['motor'] = (motor.get('record_id') if isinstance(motor, dict) else None) or UNKNOWN
        if gear:
            resolved = gears.get(axis) or {}
            entry['gearbox'] = (resolved.get('record_id') or (resolved.get('name') if resolved else None)
                                or (gear.get('record_id') if isinstance(gear, dict) else None) or UNKNOWN)
            entry['ratio'] = _number((resolved.get('ratio') or {}).get('value'))
        axes[axis] = entry
    return axes, any(_selection(spec, axis, 'motor') or _selection(spec, axis, 'gear') for axis in AXES)


def _per_axis(axes, field):
    values = [axes[axis][field] for axis in AXES]
    return values[0] if values[0] == values[1] else ' · '.join(f'{axis.upper()} {value}' for axis, value in zip(AXES, values))


def _axis_text(entry):
    ratio = UNKNOWN if entry['ratio'] is None else format(entry['ratio'], 'g')
    return f"{entry['motor']} + {entry['gearbox']} (i={ratio})"


def _binding(project, display, mode, spec):
    """The one reading of the historical binding of a run: the design record, the axes the ADVANCED spec selects (a selected motor or gear runs its own part,
    every other part of that axis runs the binding), and what a run without a record binds when it is not the fixture (drive_design.apply.modified_drive)."""
    record = display.get(DRIVE_DESIGN_KEY)
    record = record if isinstance(record, dict) and record else None
    selected = {axis: dict(motor=mode == ADVANCED and bool(_selection(spec, axis, 'motor')), gear=mode == ADVANCED and bool(_selection(spec, axis, 'gear'))) for axis in AXES}
    return dict(record=record, selected=selected, changed=None if record else modified_drive(project))


def _drive(project, components, overrides, mode, spec, binding):
    record = binding['record']
    base = _historical_binding(project, components, overrides, record)
    ratio = _shared_ratio(project, components, overrides)
    if mode == ADVANCED:
        axes, selected = _advanced_axes(spec, getattr(project, 'dt_s', None), base, ratio)
    else:
        axes = {axis: dict(motor=base[axis], gearbox=base['gearbox'], ratio=ratio, controller=base['controller']) for axis in AXES}
        selected = False
    label = ('ADVANCED ENGINEERING MODE per-axis drivetrain: ' + ' · '.join(f'{axis.upper()} {_axis_text(axes[axis])}' for axis in AXES)
             if selected else base['label'])
    ratios = {axis: axes[axis]['ratio'] for axis in AXES}
    gains = (record or {}).get('controller')
    changed = binding['changed']                   # also beside a selection: the kept axes run these parts
    parts = dict(record_parts={key: record.get(key) or UNKNOWN for key in ('az_motor', 'el_motor', 'gearbox', 'label')}) if record and selected else {}
    return dict(source=ADVANCED if selected else base['source'], label=label, az_motor=axes['az']['motor'], el_motor=axes['el']['motor'],
                gearbox=_per_axis(axes, 'gearbox'), ratio=ratios['az'] if ratios['az'] == ratios['el'] else None, per_axis_ratio=ratios,
                controller_source=_per_axis(axes, 'controller'),
                controller_gains={k: gains.get(k) for k in GAIN_KEYS} if isinstance(gains, dict) else None,
                design_assumption_deg=_positive((record or {}).get(REQUIREMENT_KEY)), **parts,
                **(dict(modified=changed['label'], current_limit_A=changed['current_limit_A']) if changed else {}))


def _maneuver(overrides):
    values, _ = split(overrides)
    index = values.pop('type', 0)                  # absent = STRAIGHT, as application/maneuvers.segments reads it
    try:
        kind = TYPES[int(index)]
    except (IndexError, TypeError, ValueError):
        kind = UNKNOWN
    return dict(type=kind, parameters=values)


def _wind_override(spec, project_speed):
    """The fields an ADVANCED wind override (advanced_spec.wind, DESIGN §5/§6) adds to environment.wind; None without one, so a record
    without an override hashes exactly as before. Numbers, booleans and enum keys only (they enter the hash): effective_speed_m_s = the
    override speed, else the project speed (speed_m_s None); validity_class = the advanced/wind.validity_class key of that speed; gust = model
    id, gain, seed, z, band, N. UNKNOWN / None when the speed or the module is not available. Labels: _wind_labels (outside the hash)."""
    raw = spec.get('wind') if isinstance(spec, dict) else None
    if raw is None:
        return None
    try:
        wind = AdvancedWindSpec.model_validate(raw)
    except ValueError:
        return None                              # an invalid spec: the run start refuses it, advanced_spec keeps what is stored
    effective = project_speed if wind.speed_m_s is None else float(wind.speed_m_s)
    try:
        module = wind_module()
    except ValueError:
        module = None
    validity = UNKNOWN if effective is None or module is None else module.validity_class(effective)
    return dict(effective_speed_m_s=effective, validity_class=validity, project_wind_ignored=wind.speed_m_s is not None,
                gust=dict(model=getattr(module, 'GUST_MODEL_ID', UNKNOWN), enabled=wind.gust_gain > 0, gain=wind.gust_gain, seed=wind.gust_seed, z_m=wind.z_m,
                          n_components=getattr(module, 'DEFAULT_COMPONENTS', None), f_min_hz=_number(getattr(module, 'F_MIN_HZ', None)),
                          f_max_hz=_number(getattr(module, 'F_MAX_HZ', None))))


def _wind_labels(wind):
    """Prose of a wind override (class label, bound source, forward-speed note, gust model text, stress label): conditions[WIND_LABELS_KEY], outside
    the hash. None without an override."""
    if not isinstance(wind, dict) or 'effective_speed_m_s' not in wind:
        return None
    effective = _number(wind.get('effective_speed_m_s'))
    try:
        module = wind_module()
    except ValueError:
        module = None
    known = module is not None and effective is not None

    def text(name):
        function = getattr(module, name, None)
        return function(effective) if known and callable(function) else UNKNOWN
    return dict(validity_label=text('validity_label'), bound_provenance=text('bound_provenance'),
                vessel_forward_speed=getattr(module, 'FORWARD_SPEED_LABEL', UNKNOWN), gust_model=getattr(module, 'GUST_MODEL_TEXT', UNKNOWN),
                stress_label=_stress_label(effective), note=WIND_LABELS_NOTE)


def _without_wind_labels(conditions):
    """conditions of a path that ignores the ADVANCED spec (Component Library)."""
    return {key: value for key, value in conditions.items() if key != WIND_LABELS_KEY} if isinstance(conditions, dict) else conditions


def _environment(components, overrides, duration_s, spec=None):
    """spec = the ADVANCED spec dict of an ADVANCED run (None otherwise): only its wind override adds fields (WIND_OVERRIDE_KEYS)."""
    ocean, wind = _parameters(components, 'ocean'), _parameters(components, 'wind')
    hs, tp = _number(ocean.get('hs_m')), _number(ocean.get('tp_s'))
    seed = ocean.get('seed')
    toward = _number(overrides.get('scenario.wind_heading_rad', wind.get('direction')))
    speed = _number(wind.get('speed'))
    return dict(sea=dict(preset=UNKNOWN if hs is None or tp is None else classify(hs, tp), hs_m=hs, tp_s=tp,
                         seed=seed if isinstance(seed, numbers.Integral) and not isinstance(seed, bool) else None),
                wind=dict(speed_m_s=speed, from_deg=None if toward is None else float(wind_from_deg(toward)), **(_wind_override(spec, speed) or {})),
                maneuver=_maneuver(overrides), duration_s=duration_s)


def _historical_environment(environment):
    """environment of a path that ignores the ADVANCED spec (Component Library: HISTORICAL): without the wind override fields."""
    environment = dict(environment)
    environment['wind'] = {key: value for key, value in _block(environment.get('wind')).items() if key not in WIND_OVERRIDE_KEYS}
    return environment


def _bound_drive(binding):
    """What a run without a record binds when it is not the fixture: the label `drive.modified` shows and the values behind it."""
    changed = binding['changed']
    return None if changed is None else dict(label=changed['label'], axes=changed['axes'], ratio=changed['ratio'], gearbox=changed['gearbox'])


def _invalid_axes(motors, dt_s):
    """numerics block of these motors: dt/τe of each one the historical RK4 cannot resolve. None when it resolves them all. A label on the run, no physics."""
    from marine_sat_sim.advanced.metrics import historical_numerical_validity
    checks = {axis: historical_numerical_validity(motor, dt_s) for axis, motor in motors.items()}
    ratios = {axis: check['dt_over_tau_e'] for axis, check in checks.items() if check['valid'] is False}
    return dict(dt_over_tau_e=ratios, dt_s=dt_s) if ratios else None


def _numerics(project, binding):
    """An ADVANCED axis with its own motor selection runs the ADVANCED integrator, every other axis the historical RK4 with the motor of the binding. A drive that
    cannot be read here is refused by the run start."""
    try:
        motors = dict(zip(AXES, binding_specs(binding['record'], binding['changed'])))
    except (AttributeError, KeyError, TypeError):
        return None
    return _invalid_axes({axis: motor for axis, motor in motors.items() if not binding['selected'][axis]['motor']}, _positive(getattr(project, 'dt_s', None)))


def _conditions(project, components, overrides):
    return dict(ocean=dict(_parameters(components, 'ocean')), heading_rad=overrides.get('scenario.heading_rad'),
                satellite_longitude_deg=_parameters(components, 'satellite').get('longitude_deg'), overrides=dict(overrides), ignored_overrides=ignored_overrides(project))


def _physics_digest(project):
    """None when the project does not carry the complete input set (for example no graph)."""
    try:
        return digest(_floats(_json_safe(project_physics_payload(project))))
    except (AttributeError, KeyError, TypeError):
        return None


def _display_keys(display):
    keys = {key: _json_safe(display[key]) for key in (REQUIREMENT_KEY, DRIVE_DESIGN_KEY, ADVANCED_KEY) if key in display}
    if isinstance(keys.get(DRIVE_DESIGN_KEY), dict):
        keys[DRIVE_DESIGN_KEY].pop(REQUIREMENT_KEY, None)    # design-time assumption: drive.design_assumption_deg only
    return keys


# ------------------------------------------------------------------------------------------------ API
def build(project, *, end_time=None):
    """Configuration record of a run about to start. end_time = the run's end when it differs from project.duration_s."""
    display = getattr(project, 'display', None)
    display = display if isinstance(display, dict) else {}
    overrides = getattr(project, 'experiment_overrides', None) or {}
    components = getattr(getattr(project, 'graph', None), 'components', None) or ()
    mode, raw_spec = _stored_mode(display)
    spec = _advanced_spec(raw_spec) if mode == ADVANCED else None
    duration_s = _positive(getattr(project, 'duration_s', None) if end_time is None else end_time)
    binding = _binding(project, display, mode, spec)
    body = _json_safe(dict(schema=SCHEMA, model_mode=mode, requirement=_requirement(display),
                           drive=_drive(project, components, overrides, mode, spec, binding),
                           environment=_environment(components, overrides, duration_s, spec), advanced_spec=spec,
                           project_physics_digest=_physics_digest(project)))
    conditions = _conditions(project, components, overrides)
    labels = _wind_labels(body['environment']['wind'])
    if labels is not None:                          # a wind override only: a record without one keeps its conditions as before
        conditions[WIND_LABELS_KEY] = labels
    return RunManifest(manifest_id=_manifest_id(body), display_keys=_display_keys(display), bound_drive=_json_safe(_bound_drive(binding)),
                       numerics=_json_safe(_numerics(project, binding)), conditions=_json_safe(conditions),
                       provenance=_json_safe(software_provenance.current()), **body)


def build_library(config, *, end_time=None, live_display=None):
    """Record of a Component Library run (gui/parametric): the scenario of config.project, the drive of the library's own component selection
    (config.components), which the project does not hold, and the path that runs them, HISTORICAL. The requirement is live_display's (the open project), else
    config.project's. The library configuration hash enters the physics digest, so a changed selection is another manifest_id."""
    base = build(config.project, end_time=end_time).to_dict()
    parts = config.components
    display = config.project.display if live_display is None else live_display

    def ratio(axis):
        return _number(parts[f'{axis}_gearbox'].parameter_set.values().get('ratio'))

    def motor_value(axis, key):
        return _number(parts[f'{axis}_motor'].parameter_set.values().get(key))
    ratios = {axis: ratio(axis) for axis in AXES}
    gearboxes = {axis: parts[f'{axis}_gearbox'].id for axis in AXES}
    gearbox = gearboxes['az'] if gearboxes['az'] == gearboxes['el'] else ' · '.join(f'{axis.upper()} {gearboxes[axis]}' for axis in AXES)
    drive = {key: value for key, value in base['drive'].items() if key != 'modified'}
    drive.update(source=LIBRARY, az_motor=parts['az_motor'].id, el_motor=parts['el_motor'].id, gearbox=gearbox,
                 ratio=ratios['az'] if ratios['az'] == ratios['el'] else None, per_axis_ratio=ratios,
                 label=f"COMPONENT LIBRARY · AZ {parts['az_motor'].id} · EL {parts['el_motor'].id} · {gearbox}",
                 controller_source=f"COMPONENT LIBRARY controller {parts['controller'].id}", controller_gains=None, design_assumption_deg=None,
                 current_limit_A={axis: motor_value(axis, 'current_limit') for axis in AXES}, kt_Nm_A={axis: motor_value(axis, 'Kt') for axis in AXES})
    body = _json_safe(dict(schema=SCHEMA, model_mode=HISTORICAL, requirement=_requirement(display), drive=drive,
                           environment=_historical_environment(base['environment']), advanced_spec=None,
                           project_physics_digest=digest(_floats(dict(project=base['project_physics_digest'], library=config.configuration_hash)))))
    motors = {axis: SimpleNamespace(L=motor_value(axis, 'L'), R=motor_value(axis, 'R')) for axis in AXES}
    return RunManifest(manifest_id=_manifest_id(body), display_keys={key: value for key, value in _display_keys(display).items() if key == REQUIREMENT_KEY},
                       numerics=_json_safe(_invalid_axes(motors, _positive(getattr(config.project, 'dt_s', None)))), conditions=_without_wind_labels(base['conditions']),
                       provenance=base['provenance'], **body)


def library_drive_line(manifest):
    """HUD line of a library drive, every number from the record: 'DRIVE LIBRARY · COMPONENT LIBRARY · AZ a · EL b · g · capacity 6.00 N m (K·I_lim·N, lossless
    gear)'. None for any other drive."""
    drive = _block(_block(_view(manifest)).get('drive'))
    if drive.get('source') != LIBRARY:
        return None
    limits, constants, ratios = _block(drive.get('current_limit_A')), _block(drive.get('kt_Nm_A')), _block(drive.get('per_axis_ratio'))
    values = {axis: None if None in (limits.get(axis), constants.get(axis), ratios.get(axis)) else limits[axis]*constants[axis]*ratios[axis] for axis in AXES}
    if None in values.values():
        capacity = 'capacity UNKNOWN'
    elif math.isclose(values['az'], values['el'], rel_tol=1e-9):
        capacity = f"capacity {values['az']:.2f} N m (K·I_lim·N, lossless gear)"
    else:
        capacity = f"capacity AZ {values['az']:.2f} / EL {values['el']:.2f} N m (K·I_lim·N, lossless gear)"
    return f"{_DRIVE_TEXT[LIBRARY]} · {drive.get('label')} · {capacity}"


def _view(manifest):
    if isinstance(manifest, RunManifest):
        return manifest.to_dict()
    return manifest if isinstance(manifest, dict) else None


def _ended(info, started):
    """(end time, its source). The run metadata stores no end time: timestamp_utc + elapsed_wall_s is labelled DERIVED."""
    if info.get('ended_utc'):
        return info['ended_utc'], 'RECORDED'
    elapsed = _number(info.get('elapsed_wall_s'))
    if started is None or elapsed is None:
        return None, None
    try:
        return (datetime.fromisoformat(started) + timedelta(seconds=elapsed)).isoformat(), 'DERIVED (timestamp_utc + elapsed_wall_s)'
    except (TypeError, ValueError):
        return None, None


def _block(value):
    return value if isinstance(value, dict) else {}


def _axis_limit(axis, advanced_axes, display_keys, core_limit, drive=None):
    """(current limit the axis ran with, its source). None = not recorded."""
    block = _block(advanced_axes.get(axis))
    if block.get('motor'):
        return _number(_block(_block(block.get('drive')).get('I_lim')).get('value')), LIMIT_ADVANCED
    named = _block(drive)
    if 'current_limit_A' in named:
        return _number(_block(named.get('current_limit_A')).get(axis)), LIMIT_DRIVE
    if named.get('source') == LIBRARY:
        return None, LIMIT_DRIVE
    record = _block(display_keys).get(DRIVE_DESIGN_KEY)
    if record:
        try:
            return _number(role_overrides(record)[f'{axis}_motor']['current_limit']), LIMIT_RECORD
        except (KeyError, TypeError, ValueError):
            return None, LIMIT_RECORD
    return core_limit, LIMIT_CORE


def _controller_law(advanced, axis):
    """The Controller Lab law the axis ran: advanced.resolved axes.<axis>.controller.law (the request) with the resolved inputs the hooks recorded
    (hook_labels.<axis>_controller_lab, else controller_lab.axes.<axis>.inputs_record) and the registry status. None = no Lab law on this axis
    (its controller is named by controller_gains and drive.controller_source)."""
    resolved_axis = _block(_block(_block(advanced.get('resolved')).get('axes')).get(axis))
    law = _block(resolved_axis.get('controller')).get('law')
    if not isinstance(law, dict):
        return None
    lab, labels = _block(_block(_block(advanced.get('controller_lab')).get('axes')).get(axis)), _block(advanced.get('hook_labels'))
    hooked = labels.get(f'{axis}_controller_lab')
    return dict(family=law.get('family'), request=law, inputs_record=hooked if isinstance(hooked, dict) else lab.get('inputs_record'),
                status=lab.get('status'), diagnostic=lab.get('diagnostic'), warning=lab.get('warning') or labels.get(f'{axis}_controller_lab_warning'),
                level=lab.get('level'), output_unit=lab.get('output_unit'))


def _resolved(data, info):
    """What the solver bound, per axis, from the run metadata. None without a recorded configuration."""
    config = _block(info.get('configuration'))
    axes, pids = config.get('axes') or [], config.get('pid') or []
    if not axes:
        return None
    core_limit = _number(_block(config.get('actuator_limits')).get('current_limit_A'))
    advanced = _block(info.get('advanced'))
    advanced_axes = _block(_block(advanced.get('resolved')).get('axes'))
    out = dict(source='run metadata (configuration, advanced.resolved)', note=REQUEST_LABEL, core_current_limit_A=core_limit)
    for index, axis in enumerate(AXES):
        block = _block(axes[index]) if index < len(axes) else {}
        motor, gear = _block(block.get('motor')), _block(block.get('gearbox'))
        pid = _block(pids[index]) if index < len(pids) else {}
        limit, source = _axis_limit(axis, advanced_axes, data.get('display_keys'), core_limit, data.get('drive'))
        out[axis] = dict(controller_gains={key: _number(pid.get(key)) for key in GAIN_KEYS}, current_limit_A=limit, current_limit_source=source,
                         kt_Nm_A=_number(motor.get('kt_Nm_A')), voltage_limit_V=_number(motor.get('voltage_limit_V')), ratio=_number(gear.get('ratio')),
                         controller_law=_controller_law(advanced, axis))
    return out


def _seed(parameters):
    seed = _block(parameters).get('seed')
    return seed if isinstance(seed, numbers.Integral) and not isinstance(seed, bool) else None


def _integrators(data, info, advanced_axes):
    """(per-axis integrator, its source): advanced.resolved for an ADVANCED run; RK4 of the core engine for a HISTORICAL record whose solver text names
    it; None = NOT RECORDED."""
    if advanced_axes:
        return {axis: _block(advanced_axes.get(axis)).get('integrator') for axis in AXES}, 'advanced.resolved.axes.*.integrator'
    solver = info.get('solver')
    if data.get('model_mode') == HISTORICAL and isinstance(solver, str) and 'RK4' in solver:
        return {axis: 'RK4' for axis in AXES}, HISTORICAL_INTEGRATOR_SOURCE
    return {axis: None for axis in AXES}, NOT_RECORDED


def _run_inputs(data, info):
    """Named run inputs (G-052) read from the run metadata only: sensor parameters and seeds, solver / integrator, heading and target. None without a
    recorded configuration (a record finalized without run metadata names none: NOT RECORDED)."""
    config = _block(info.get('configuration'))
    if not config:
        return None
    resolved = _block(_block(info.get('advanced')).get('resolved'))
    integrator, integrator_source = _integrators(data, info, _block(resolved.get('axes')))
    encoders, currents = config.get('encoders') or [], config.get('current_sensors') or []
    waves = _block(config.get('waves'))
    return dict(schema=RUN_INPUTS_SCHEMA, source=RUN_INPUTS_SOURCE,
                sensors=dict(imu=config.get('imu'), encoders=encoders, current_sensors=currents,
                             seeds=dict(imu=_seed(config.get('imu')), encoders=[_seed(e) for e in encoders], current_sensors=[_seed(s) for s in currents]),
                             run_seeds=info.get('seeds')),
                solver=dict(method=info.get('solver'), solver_version=info.get('solver_version'), dt_s=_number(info.get('dt_s')),
                            duration_s=_number(info.get('duration_s')), engine=resolved.get('engine'), substeps=resolved.get('substeps'),
                            integrator=integrator, integrator_source=integrator_source),
                heading=dict(sea_direction_rad=_number(waves.get('direction_rad')), sea_direction_source='configuration.waves.direction_rad (scenario.heading_rad override applied)',
                             prescribed_maneuver=config.get('heading_maneuver')),
                target=dict(satellite=config.get('satellite'), geodetic_rad_rad_m=config.get('geodetic_rad_rad_m')),
                wind=config.get('wind'))


def _amps(value):
    return f'{round(float(value), 2)} A'


def _core_note(resolved):
    """'CORE METADATA FIELD STALE: 3.0 A; RUN LIMIT 5.41 A (AUTHORITATIVE: MANIFEST)' when the locked core field is not the limit that ran."""
    core = (resolved or {}).get('core_current_limit_A')
    limits = {axis: resolved[axis]['current_limit_A'] for axis in AXES} if resolved else {}
    if core is None or None in limits.values() or all(math.isclose(limit, core, rel_tol=1e-9) for limit in limits.values()):
        return None
    ran = _amps(limits['az']) if math.isclose(limits['az'], limits['el'], rel_tol=1e-9) else f"AZ {_amps(limits['az'])} / EL {_amps(limits['el'])}"
    return f'CORE METADATA FIELD STALE: {_amps(core)}; RUN LIMIT {ran} (AUTHORITATIVE: MANIFEST)'


def finalize(manifest, metadata_or_run_info, *, run_folder=None):
    """Manifest dict + 'run' block read from the run metadata (controller.metadata) or an equivalent dict. The controller holds
    the run folder outside its metadata, so it is passed as run_folder (or as info['run_folder']). Nothing here enters the hash."""
    data = _view(manifest)
    if data is None:
        raise TypeError('finalize needs a RunManifest or a manifest dict')
    info = metadata_or_run_info if isinstance(metadata_or_run_info, dict) else {}
    identities = info.get('identities') if isinstance(info.get('identities'), dict) else {}
    folder = run_folder if run_folder is not None else info.get('run_folder')
    started = info.get('started_utc') or info.get('timestamp_utc')
    ended, ended_source = _ended(info, started)
    run = dict(run_id=info.get('run_id'), run_folder=None if folder is None else str(folder),
               status=info.get('run_state') or info.get('status') or UNKNOWN, started_utc=started, ended_utc=ended, ended_utc_source=ended_source,
               legacy_fingerprint=dict(value=info.get('scientific_fingerprint'), label=PROJECT_ONLY, note=LEGACY_NOTE),
               physics_identity=identities.get('physics_identity'), effective_identity=effective_identity(info), identities={},
               resolved=_resolved(data, info), inputs=_run_inputs(data, info))
    if data.get('model_mode') == ADVANCED:
        advanced = identities.get('advanced') if isinstance(identities.get('advanced'), dict) else {}
        run['identities']['advanced'] = dict(fingerprint=advanced.get('fingerprint'))
    note = _core_note(run['resolved'])
    return dict(_json_safe(data), run=_json_safe(run), **({'core_metadata_note': note} if note else {}))


def _result_digest(record):
    run = record.get('run') if isinstance(record.get('run'), dict) else {}
    text = _dumps([run.get('run_id'), record.get('manifest_id'), _json_safe(record.get('result'))])
    return hashlib.sha256(text.encode('utf-8')).hexdigest()


def seal_result(record):
    """The record with result_hash = sha256(run_id, manifest_id, result)."""
    return dict(record, result_hash=_result_digest(record))


def verified_result(record):
    """The record's result when its digest matches; None = NOT RECORDED (no digest counts as no match: nothing vouches for the result)."""
    data = _view(record)
    if not data or not isinstance(data.get('result'), dict) or data.get('result_hash') != _result_digest(data):
        return None
    return data['result']


def write_sidecar(manifest_dict, path):
    """Atomic write (a crash leaves the previous file or nothing). OSError reaches the caller. Returns the path."""
    data = _view(manifest_dict)
    if data is None:
        raise TypeError('write_sidecar needs a RunManifest or a manifest dict')
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    temporary = path.with_name(f'{path.name}.{uuid.uuid4().hex}.tmp')
    try:
        temporary.write_text(_dumps(_json_safe(data), indent=2), encoding='utf-8')
        os.replace(temporary, path)
    finally:
        if temporary.exists():
            temporary.unlink()
    return path


def read_sidecar(path):
    """Manifest dict, or None when the file is missing, corrupt, of another schema or not matching its own manifest_id."""
    try:
        data = json.loads(Path(path).read_text(encoding='utf-8'))
        if not isinstance(data, dict) or data.get('schema') != SCHEMA or any(key not in data for key in ID_FIELDS):
            return None
        return data if data.get('manifest_id') == _manifest_id(data) else None
    except (OSError, TypeError, ValueError):
        return None


def requirement_text(deg):
    """The requirement as it was entered, not rounded for display: the box holds up to REQUIREMENT_DECIMALS decimals (gui/drive_design)."""
    text = format(float(deg), f'.{REQUIREMENT_DECIMALS}f').rstrip('0').rstrip('.')
    return text if text and float(text) == float(deg) else format(float(deg), 'g')          # a record older than the box rule keeps its value


def requirement_label(manifest):
    """'0.25°' | 'NOT DEFINED' | 'NOT RECORDED'."""
    data = _view(manifest)
    requirement = data.get('requirement') if data else None
    if not isinstance(requirement, dict):
        return NOT_RECORDED
    if requirement.get('status') == NOT_DEFINED:
        return NOT_DEFINED_LABEL
    deg = _positive(requirement.get('deg'))
    return f'{requirement_text(deg)}°' if requirement.get('status') == DEFINED and deg is not None else NOT_RECORDED


def _hashed_record(drive):
    """True when the hashed block says a design record bound this run: DRIVE DESIGN, the record parts of an ADVANCED selection, or (a record older than those parts)
    the record's controller request."""
    return drive.get('source') == DRIVE_DESIGN or 'record_parts' in drive or (drive.get('source') == ADVANCED and drive.get('controller_gains') is not None)


def _gains(values):
    return {key: _number(_block(values).get(key)) for key in GAIN_KEYS}


def _record_problem(drive, record, data):
    """The record copy against the hashed block, part by part. An axis with its own ADVANCED selection does not run the record; record_parts hold all of it."""
    if not record:
        return 'the hashed drive block names a design record, the record copy is missing'
    if drive.get('controller_gains') is not None and _gains(record.get('controller')) != _gains(drive.get('controller_gains')):
        return 'record controller gains are not the hashed request'
    if drive.get('source') == DRIVE_DESIGN and (record.get('label') or UNKNOWN) != drive.get('label'):
        return f"record label {record.get('label')!r} is not the hashed {drive.get('label')!r}"
    if 'record_parts' in drive:
        for key, value in _block(drive.get('record_parts')).items():
            if (record.get(key) or UNKNOWN) != value:
                return f'record {key} {record.get(key)!r} is not the hashed {value!r}'
        return None
    spec = data.get('advanced_spec')
    for axis in AXES:
        motor, gearbox = axis_drive(data, axis)
        if not _selection(spec, axis, 'motor') and (record.get(f'{axis}_motor') or UNKNOWN) != motor:
            return f"record {axis}_motor {record.get(f'{axis}_motor')!r} is not the hashed {motor!r}"
        if not _selection(spec, axis, 'gear') and (record.get('gearbox') or UNKNOWN) != gearbox:
            return f"record gearbox {record.get('gearbox')!r} is not the hashed {gearbox!r}"
    return None


_FIXTURE_MOTOR_IDS = {BASELINE_MOTOR.id, BASELINE_MOTOR_DEFINITION}       # a project without an engineering assembly names the fixture by its scenario id


def _bound_problem(drive, bound, data):
    """bound_drive against the hashed block: label, the ratio and motor of every axis the binding runs (not a selected part), current limits."""
    if drive.get('modified') != bound.get('label'):
        return f"bound_drive label {bound.get('label')!r} is not the hashed {drive.get('modified')!r}"
    spec = data.get('advanced_spec'); ratios = _block(drive.get('per_axis_ratio')) or {axis: drive.get('ratio') for axis in AXES}
    for axis in AXES:
        if not _selection(spec, axis, 'gear') and ratios.get(axis) is not None and _number(bound.get('ratio')) != ratios.get(axis):
            return f"bound_drive ratio {bound.get('ratio')!r} is not the hashed {ratios.get(axis)!r} of {axis.upper()}"
        hashed, held = axis_drive(data, axis)[0], _block(_block(bound.get('axes')).get(axis)).get('id')
        if not _selection(spec, axis, 'motor') and hashed != held and not {hashed, held} <= _FIXTURE_MOTOR_IDS:
            return f'bound_drive motor {held!r} of {axis.upper()} is not the hashed {hashed!r}'
    limits = _block(drive.get('current_limit_A'))
    for axis in AXES:
        block = _block(_block(bound.get('axes')).get(axis))
        if limits and _number(_block(block.get('values')).get('current_limit')) != limits.get(axis):
            return f'bound_drive current limit of {axis.upper()} is not the hashed value'
    return None


def drive_record_problem(manifest):
    """Why the drive fields outside the hash disagree with the hashed `drive` block, None = they agree. A record older than bound_drive has nothing to compare there."""
    data = _view(manifest) or {}
    drive = _block(data.get('drive'))
    source = drive.get('source')
    record = _block(_block(data.get('display_keys')).get(DRIVE_DESIGN_KEY))
    if source in (None, LIBRARY):
        return None
    if record and not _hashed_record(drive):
        return f'a design record {record.get("label")!r} beside a hashed drive without one'
    if _hashed_record(drive):
        return _record_problem(drive, record, data)
    bound = data.get('bound_drive')
    if isinstance(bound, dict):
        return _bound_problem(drive, bound, data)
    return 'the hashed drive block names a modified drive, bound_drive is missing' if 'bound_drive' in data and drive.get('modified') else None


def run_record_problem(manifest):
    """Why a run record cannot be believed: its hashed fields no longer give its own manifest_id (a hand edit of the requirement, the environment, the drive …),
    or its outside fields disagree with them (drive_record_problem). None = neither. A dict that lacks the hashed fields is no record to check here."""
    data = _view(manifest) or {}
    if data.get('manifest_id') is not None and all(key in data for key in ID_FIELDS):
        try:
            same = data['manifest_id'] == _manifest_id(data)
        except (TypeError, ValueError):
            same = False
        if not same:
            return f"manifest_id {str(data['manifest_id'])[:12]} does not match the recorded configuration: the record was edited or damaged"
    return drive_record_problem(data)


def record_altered(manifest):
    """True when run_record_problem is the manifest_id itself."""
    problem = run_record_problem(manifest)
    return bool(problem) and problem.startswith('manifest_id ')


def numerically_invalid(manifest):
    """'NUMERICALLY INVALID UNDER HISTORICAL SOLVER (AZ dt/τe 9.58 · EL dt/τe 9.58)' for a run the historical RK4 did not resolve, else None. A record older than
    the numerics field reads the validity its design record stored."""
    from marine_sat_sim.advanced.metrics import INVALID_LABEL
    data = _view(manifest) or {}
    ratios = _block(_block(data.get('numerics')).get('dt_over_tau_e'))
    if 'numerics' not in data and data.get('model_mode') == HISTORICAL:
        check = _block(_block(_block(data.get('display_keys')).get(DRIVE_DESIGN_KEY)).get('numerical_validity'))
        ratios = {axis: _block(check.get(axis)).get('dt_over_tau_e') for axis in AXES if _block(check.get(axis)).get('valid') is False}
    if not ratios:
        return None
    return f"{INVALID_LABEL} ({' · '.join(f'{axis.upper()} dt/τe {_number(ratios[axis]) or 0.:.2f}' for axis in AXES if axis in ratios)})"


def summary_line(manifest):
    """HISTORICAL · DRIVE BASELINE · REQ 0.25° · WIND 15.0 m/s FROM 225° · MODERATE · 20 s"""
    data = _view(manifest)
    if not data or not isinstance(data.get('drive'), dict) or not isinstance(data.get('environment'), dict):
        return NOT_RECORDED
    environment = data['environment']
    sea, wind = environment.get('sea') or {}, environment.get('wind') or {}
    duration = _number(environment.get('duration_s'))
    wind_text = _wind_text(wind, _block(data.get('conditions')).get(WIND_LABELS_KEY))
    overridden = (PID_OVERRIDDEN,) if OVERRIDDEN_CONTROLLER in str(data['drive'].get('controller_source')) else ()
    drive_text = _DRIVE_TEXT.get(data['drive'].get('source'), 'DRIVE UNKNOWN')
    if data['drive'].get('modified'):                # beside an ADVANCED selection the kept axes run the modified parts
        drive_text = f"{drive_text} · KEPT AXES {data['drive']['modified']}" if data['drive'].get('source') == ADVANCED else data['drive']['modified']
    parts = (data.get('model_mode') or UNKNOWN, drive_text, *overridden,
             f'REQ {requirement_label(data)}', wind_text, sea.get('preset') or UNKNOWN,
             'DURATION UNKNOWN' if duration is None else f'{duration:g} s')
    ignored = _block(data.get('conditions')).get('ignored_overrides')
    return ' · '.join(parts + tuple(label for label in (diagnostic_label(data), research_aid_label(data)) if label)
                      + ((f"{OVERRIDES_IGNORED}: {', '.join(ignored)}",) if ignored else ()))


def conditions_label(manifest):
    """'WIND 5.0 m/s FROM 225° · MODERATE · 8 s': the conditions a run was configured with (NOT RECORDED without a record)."""
    data = _view(manifest)
    environment = data.get('environment') if data else None
    if not isinstance(environment, dict):
        return NOT_RECORDED
    sea, wind = environment.get('sea') or {}, environment.get('wind') or {}
    duration = _number(environment.get('duration_s'))
    return ' · '.join((_wind_text(wind, _block(data.get('conditions')).get(WIND_LABELS_KEY)), sea.get('preset') or UNKNOWN,
                       'DURATION UNKNOWN' if duration is None else f'{duration:g} s'))


def _stress_label(speed):
    """advanced/wind.STRESS_LABEL above its normal operating bound, else None (None too without the module)."""
    try:
        module = wind_module()
    except ValueError:
        return None
    bound = getattr(module, 'NORMAL_MAX_MPS', None)
    return getattr(module, 'STRESS_LABEL', None) if speed is not None and bound is not None and speed > bound else None


def _wind_text(wind, labels=None):
    """'WIND 15.0 m/s FROM 225°'; a record with an ADVANCED wind override shows the speed that ran:
    'WIND 30.0 m/s FROM 225° · ADVANCED WIND OVERRIDE (project 10.0 m/s ignored) · GUST gain 1 seed 3 · SEVERE OPERATING … · WIND-ONLY STRESS …'.
    labels = conditions[WIND_LABELS_KEY]; a record written before that key read its label from environment.wind, else the class key."""
    speed, from_deg = _number(wind.get('speed_m_s')), _number(wind.get('from_deg'))
    direction = UNKNOWN if from_deg is None else format(from_deg, '.0f') + '°'
    if 'effective_speed_m_s' not in wind:
        return 'WIND UNKNOWN' if speed is None else f'WIND {speed:.1f} m/s FROM {direction}'
    effective, gust = _number(wind.get('effective_speed_m_s')), _block(wind.get('gust'))
    ignored = f' (project {speed:.1f} m/s ignored)' if wind.get('project_wind_ignored') is True and speed is not None else ''
    parts = ['WIND UNKNOWN' if effective is None else f'WIND {effective:.1f} m/s FROM {direction}', WIND_OVERRIDE_LABEL + ignored]
    if gust.get('enabled') is True:
        parts.append(f"GUST gain {format(_number(gust.get('gain')) or 0., 'g')} seed {gust.get('seed')}")
    parts.append(str(_block(labels).get('validity_label') or wind.get('validity_label') or wind.get('validity_class') or UNKNOWN))
    stress = _stress_label(effective)
    return ' · '.join(parts + ([stress] if stress else []))


def estimator_aid_label(manifest):
    """'IDEAL TRUTH-DERIVED AID — DIAGNOSTIC / NOT A SENSOR' (advanced.estimator.IDEAL_AID_LABEL) when the recorded ADVANCED spec selects
    AIDED_CF with the truth-derived acceleration aid, else None. Same condition as EstimatorSpec.display_label()."""
    from marine_sat_sim.advanced.estimator import IDEAL_AID_LABEL
    data = _view(manifest) or {}
    spec = data.get('advanced_spec') if data.get('model_mode') == ADVANCED else None
    estimator = spec.get('estimator') if isinstance(spec, dict) else None
    if isinstance(estimator, dict) and estimator.get('kind') == 'AIDED_CF' and estimator.get('accel_aid', 'SIMULATED_SHIP_KINEMATICS') != 'NONE':
        return IDEAL_AID_LABEL
    return None


def research_aid_label(manifest):
    """'RESEARCH / SYNTHETIC AID' when the recorded ADVANCED spec selects SENSOR_AIDED_CF (the simulated GNSS aid of advanced/sensor_aid.py)
    or REALISTIC_AIDED_EKF (advanced/realistic_aid.py), else None.
    It is not a diagnostic: the attitude comes from simulated sensors, whose parameters are ASSUMED corners, not product data."""
    data = _view(manifest) or {}
    spec = data.get('advanced_spec') if data.get('model_mode') == ADVANCED else None
    estimator = spec.get('estimator') if isinstance(spec, dict) else None
    return RESEARCH_AID_LABEL if isinstance(estimator, dict) and estimator.get('kind') in RESEARCH_AID_KINDS else None


def diagnostic_label(manifest):
    """Label of a run whose attitude is not a sensor's: the ideal truth-derived aid or the ground-truth diagnostic. None for any other estimator."""
    from marine_sat_sim.advanced.estimator import DIAGNOSTIC_LABEL
    data = _view(manifest) or {}
    spec = data.get('advanced_spec') if data.get('model_mode') == ADVANCED else None
    estimator = spec.get('estimator') if isinstance(spec, dict) else None
    if isinstance(estimator, dict) and estimator.get('kind') == 'GROUND_TRUTH_DIAGNOSTIC':
        return f'GROUND_TRUTH_DIAGNOSTIC — {DIAGNOSTIC_LABEL}'
    return estimator_aid_label(data)


def axis_drive(manifest, axis):
    """(motor, gearbox) recorded for one axis; a shared gearbox is one value in the record, per-axis gearboxes read 'AZ a · EL b'."""
    drive = (_view(manifest) or {}).get('drive')
    drive = drive if isinstance(drive, dict) else {}
    gearbox, prefix = str(drive.get('gearbox') or UNKNOWN), f'{axis.upper()} '
    parts = [part[len(prefix):] for part in gearbox.split(' · ') if part.startswith(prefix)]
    return drive.get(f'{axis}_motor'), parts[0] if parts else gearbox
