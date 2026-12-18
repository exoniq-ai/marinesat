"""Official-datasheet reference products added beside the original 15-record evidence library.

Records live in data/component_library/component_sources_extension.json and are validated with
the same evidence rules as components.library (manufacturer provenance with an https reference,
KNOWN values need a value, UNKNOWN stays null). Two deliberate differences: units are kept exactly
as printed in the datasheet (no conversion into the library's SI unit vocabulary) and three
categories exist that the scientific library does not model (WIND SENSOR, INCLINOMETER, CONNECTOR).
No record here can bind executable physics or claim manufacturer CAD."""
import json
from pathlib import Path
from typing import Literal

from pydantic import model_validator

from marine_sat_sim.components.library import CATEGORIES, Evidence, LibraryParameter, LibraryRecord, ROOT

EXTRA_CATEGORIES = ('WIND SENSOR', 'INCLINOMETER', 'CONNECTOR')
ALL_CATEGORIES = tuple(CATEGORIES) + EXTRA_CATEGORIES
PATH = ROOT/'data/component_library/component_sources_extension.json'


class DatasheetParameter(LibraryParameter):
    label: str = ''

    @model_validator(mode='after')
    def valid(self):                          # same rules as LibraryParameter except the unit vocabulary
        if not self.unit or len(self.unit) > 24: raise ValueError('Datasheet unit missing or malformed')
        if (self.value is None) != (self.availability == 'UNKNOWN'):
            raise ValueError('UNKNOWN requires null; KNOWN requires a value')
        if self.availability == 'KNOWN' and not self.evidence.source_classification.startswith('MANUFACTURER'):
            raise ValueError('Extension values must come from the manufacturer')
        if not (self.evidence.source_url_or_reference or '').startswith('https://'):
            raise ValueError('Manufacturer value requires an https source reference')
        if self.physics_effect != 'REFERENCE_ONLY': raise ValueError('Datasheet values never drive physics')
        return self


class ReferenceProduct(LibraryRecord):
    parameters: dict[str, DatasheetParameter]
    binding_class: Literal['VISUAL-REFERENCE ONLY', 'REFERENCE ONLY · UNSUPPORTED VISUAL']
    verification: str
    attachment_slots: list[str]

    @model_validator(mode='after')
    def validate_record(self):                # overrides the parent check: extended categories, stricter binding
        if self.component_type not in ALL_CATEGORIES: raise ValueError('Unsupported component category')
        if self.collection != 'MANUFACTURER COMPONENTS' or not self.manufacturer:
            raise ValueError('Extension records are manufacturer products only')
        if not (self.provenance.source_url_or_reference or '').startswith('https://') or \
                self.provenance.source_classification != 'MANUFACTURER_DATASHEET':
            raise ValueError('Official manufacturer datasheet reference required')
        if not self.provenance.retrieved_date: raise ValueError('Retrieval date required')
        if self.executable_definition_id or self.physics_model_status == 'EXISTING_ADAPTER':
            raise ValueError('Reference products cannot bind physics')
        if self.visual_status in ('EXACT_MANUFACTURER_CAD', 'DIMENSIONALLY_DERIVED_VISUAL') or self.cad_reference:
            raise ValueError('No manufacturer CAD is bundled; representation must be generic or representative')
        if (self.visual_status == 'NO_SPECIFIC_VISUAL') != (self.binding_class != 'VISUAL-REFERENCE ONLY'):
            raise ValueError('Binding class must match the visual representation')
        if not self.parameters: raise ValueError('At least one verified specification required')
        return self


def load_extension(existing=None, path=PATH):
    data = json.loads(Path(path).read_text(encoding='utf-8'))
    records = {}
    for item in data['components']:
        record = ReferenceProduct.model_validate(item)
        if record.component_id in records or (existing and record.component_id in existing):
            raise ValueError('Duplicate library ID: ' + record.component_id)
        records[record.component_id] = record
    return records


def representation(record):
    """MODEL-BINDED / VISUAL-REFERENCE ONLY / UNSUPPORTED, as shown in the library."""
    if getattr(record, 'executable_definition_id', None): return 'MODEL-BINDED'
    if getattr(record, 'binding_class', None): return record.binding_class
    return 'VISUAL-REFERENCE ONLY' if record.visual_status != 'NO_SPECIFIC_VISUAL' else 'REFERENCE ONLY · UNSUPPORTED VISUAL'


# ---------------------------------------------------------------- unified real-product library
# Model-binding eligibility is decided against the ACTUAL executable model requirements
# (components.catalog MOTOR/ENCODER/IMU/CURRENT dictionaries, gearbox 'ratio') and the existing
# binding validator (components.binding.validate_definition), never against an example list.
#   A  MODEL-BINDABLE NOW     every required input verified and accepted by the validator
#   B  PARTIALLY VERIFIED     some required inputs verified, others not in the datasheet
#   C  REFERENCE ONLY         insufficient data or outside the executable model's binding range
#   D  UNSUPPORTED FAMILY     MarineSat has no executable model for this family
ELIGIBILITY_LABELS = {'A': 'A · MODEL-BINDABLE NOW', 'B': 'B · PARTIALLY VERIFIED',
                      'C': 'C · REFERENCE ONLY', 'D': 'D · UNSUPPORTED FAMILY'}
BINDINGS_PATH = ROOT/'data/component_library/component_bindings.json'
_SOFTWARE = {'tilt_filter_time_s': 'MarineSat complementary-filter time constant (software setting, not a product property)'}


def _num(value):
    """Numeric datasheet value; an exact printed fraction such as '13/3' is evaluated, ranges are not."""
    if isinstance(value, bool):
        return None
    if isinstance(value, (int, float)):
        return float(value)
    import re
    m = re.fullmatch(r'\s*(\d+(?:\.\d+)?)\s*/\s*(\d+(?:\.\d+)?)\s*', str(value))
    return float(m.group(1))/float(m.group(2)) if m and float(m.group(2)) else None


def _find(record, *patterns, units=None):
    """First verified numeric datasheet value whose label/key contains all words of a pattern."""
    for key, p in record.parameters.items():
        label = (getattr(p, 'label', '') or key.replace('_', ' ')).lower()
        for pattern in patterns:
            if all(word in label for word in pattern.split()) and _num(p.value) is not None and (units is None or p.unit in units):
                return _num(p.value), p.unit, getattr(p, 'label', '') or key
    return None


VERIFICATION_PATH = PATH.with_name('component_verification_20261029.json')
SAMPLE_RATE_HZ = 100.          # fixed MarineSat sensor scheduler (components.binding.validate_definition)
TILT_FILTER_FIXTURE_S = .5    # MarineSat complementary tilt observer time constant (catalog IMU fixture)
_PI = 3.141592653589793


def load_verification(path=VERIFICATION_PATH):
    """Official datasheet values added on 2026-10-29 for existing records (manufacturer statements only)."""
    try:
        return json.loads(Path(path).read_text(encoding='utf-8'))
    except FileNotFoundError:
        return {'records': {}, 'not_found': {}}


def _apply_verification(records, data):
    from marine_sat_sim.components.library import Evidence
    for key, spec in data.get('records', {}).items():
        record = records.get(key)
        if record is None:
            continue
        for pkey, p in spec['parameters'].items():
            if pkey in record.parameters:
                continue
            evidence = Evidence(source_classification='MANUFACTURER_DATASHEET', source_name=spec['source_name'],
                                source_url_or_reference=spec['source_url'], revision_date=spec.get('revision'),
                                retrieved_date=data.get('retrieved'), notes='Datasheet text: ' + p.get('notes', ''))
            record.parameters[pkey] = DatasheetParameter(label=p['label'], value=p['value'], unit=p['unit'], evidence=evidence,
                                                         availability='KNOWN', physics_effect='REFERENCE_ONLY')
    return records


def _entry(value, unit, label, status='VERIFIED', formula='', inputs=(), note=''):
    return dict(value=float(value), unit=unit, label=label, status=status, formula=formula, inputs=list(inputs), note=note)


def _max_axis(record, *patterns, units):
    """Worst (largest) value among per-axis datasheet rows that match any pattern."""
    best = None
    for key, p in record.parameters.items():
        label = (getattr(p, 'label', '') or key.replace('_', ' ')).lower()
        for pattern in patterns:
            if all(word in label for word in pattern.split()) and _num(p.value) is not None and p.unit in units:
                hit = (_num(p.value), p.unit, getattr(p, 'label', '') or key)
                if best is None or hit[0] > best[0]:
                    best = hit
    return best


def binding_inputs(record):
    """Executable-model inputs with provenance status:
       VERIFIED       datasheet value, exact unit conversion only
       DERIVED        computed from datasheet values with the stated formula (never presented as manufacturer-stated)
       MODEL SETTING  a MarineSat model parameter that is not a product property (fixture value, labelled)
    Returns {model_key: dict(value, unit, label, status, formula, inputs, note)}."""
    t = record.component_type; out = {}
    if t == 'GEARBOX':
        hit = _find(record, 'ratio', 'reduction', units=('1',))
        if hit: out['ratio'] = _entry(hit[0], '1', hit[2])
    elif t == 'MOTOR':
        conv = {'Ω': 1., 'ohm': 1., 'Ohm': 1.}
        # Three-phase (PMSM) datasheets state line-to-line / rms quantities; mapping them onto the brushed-DC armature model
        # is an interpretation, so those rows are DERIVED with the mapping stated (A4-04), never presented as DC datasheet values.
        hit = _find(record, 'terminal resistance', 'resistance line', units=tuple(conv))
        if hit:
            if 'line' in hit[2].lower():
                out['R'] = _entry(hit[0], 'ohm', hit[2], status='DERIVED', formula='R_dc ≡ R_line-line', inputs=[hit[2]],
                                  note='DC-equivalent interpretation of a 3-phase line-to-line resistance (the executable model is a brushed-DC armature)')
            else:
                out['R'] = _entry(hit[0], 'ohm', hit[2])
        hit = _find(record, 'inductance', units=('mH', 'H'))
        if hit:
            scale = 1e-3 if hit[1] == 'mH' else 1.; unit_note = 'mH → H' if hit[1] == 'mH' else ''
            if 'line' in hit[2].lower() or 'R' in out and out['R']['status'] == 'DERIVED':
                out['L'] = _entry(hit[0]*scale, 'H', hit[2], status='DERIVED', formula='L_dc ≡ L_line-line', inputs=[hit[2]],
                                  note='DC-equivalent interpretation of a 3-phase line-to-line inductance' + ('; ' + unit_note if unit_note else ''))
            else:
                out['L'] = _entry(hit[0]*scale, 'H', hit[2], note=unit_note)
        hit = _find(record, 'torque constant', 'torque sensitivity', units=('mNm/A', 'N m/A', 'Nm/A', 'Nm/Arms'))
        if hit:
            if hit[1] == 'Nm/Arms':
                out['Kt'] = _entry(hit[0], 'N m/A', hit[2], status='DERIVED', formula='Kt_dc ≡ Kt [Nm/Arms]', inputs=[hit[2]],
                                   note='Nm/Arms taken as N m/A (sinusoidal commutation, rms current); for a 3-phase machine Kt/Ke = √3 in these units, '
                                        'which the DC model (Kt = Ke) forbids — the datasheet pair cannot bind unchanged')
            else:
                out['Kt'] = _entry(hit[0]*(1e-3 if hit[1] == 'mNm/A' else 1.), 'N m/A', hit[2])
        hit = _find(record, 'speed constant', units=('rpm/V',))
        if hit: out['Ke'] = _entry(60./(2*_PI*hit[0]), 'V s/rad', hit[2],
                                  note='Ke = 1/Kn, exact unit conversion rpm/V → V s/rad (datasheet row); the executable binding uses Ke = Kt '
                                       '(reciprocity axiom of the DC model) and keeps this value as ds_speed_constant')
        else:
            hit = _find(record, 'back emf constant', units=('Vrms/kRPM',))
            if hit: out['Ke'] = _entry(hit[0]/1000.*60./(2*_PI), 'V s/rad', hit[2], status='DERIVED', formula='Ke_dc ≡ Kb [Vrms/kRPM] · 60/(2π·1000)',
                                      inputs=[hit[2]], note='DC-equivalent interpretation of a 3-phase rms back-EMF constant; exact unit conversion only; '
                                                            'the executable binding uses Ke = Kt (reciprocity axiom of the DC model)')
        hit = _find(record, 'rotor inertia', units=('gcm²', 'kg-cm²', 'kg-m²', 'kg m²'))
        if hit: out['J_rotor'] = _entry(hit[0]*{'gcm²': 1e-7, 'kg-cm²': 1e-4}.get(hit[1], 1.), 'kg m²', hit[2])
        hit = _find(record, 'nominal voltage', units=('V',))
        if hit: out['voltage_limit'] = _entry(hit[0], 'V', hit[2])
        hit = _find(record, 'nominal current', 'continuous current', 'continuous stall current', units=('A', 'Arms'))
        if hit: out['current_limit'] = _entry(hit[0], 'A', hit[2])
        hit = _find(record, 'max permissible speed', 'max. permissible speed', units=('rpm',))
        if hit: out['speed_limit'] = _entry(hit[0]*2*_PI/60., 'rad/s', hit[2], status='MODEL SETTING', formula='speed_limit = n_max · 2π/60',
                                           inputs=[hit[2]], note='drive governor set-point taken as datasheet max speed (speed_limit is the '
                                                                 'CurrentSpeedLimiter policy of the MarineSat drive, not a motor property); rpm → rad/s')
        i0 = _find(record, 'no load current', units=('mA', 'A')); n0 = _find(record, 'no load speed', units=('rpm',))
        if 'Kt' in out and i0 and n0 and n0[0] > 0:
            amps = i0[0]*(1e-3 if i0[1] == 'mA' else 1.); omega0 = n0[0]*2*_PI/60.
            out['B'] = _entry(out['Kt']['value']*amps/omega0, 'N m s/rad', 'equivalent viscous damping at no load', status='DERIVED',
                              formula='B = Kt · I0 / ω0', inputs=[out['Kt']['label'], i0[2], n0[2]],
                              note='all no-load friction torque (Kt·I0) attributed to viscous loss at the no-load speed; '
                                   'an equivalent, not a manufacturer-stated damping')
    elif t == 'IMU':
        gyro = _max_axis(record, 'gyro noise density', 'gyro rate noise density', 'gyroscope noise density',
                         units=('deg/s/√Hz', 'deg/s/sqrt(Hz)', 'º/s/√Hz', '°/s/√Hz'))
        source = None
        if gyro:
            density_rad = gyro[0]*_PI/180.; source = (gyro[2], 'deg/s/√Hz → rad/s/√Hz')
        else:
            arw = _max_axis(record, 'angular random walk', units=('deg/√h',))
            if arw:
                density_rad = arw[0]/60.*_PI/180.; source = (arw[2], 'N = ARW/60 (deg/√h → deg/s/√Hz), then rad')
        if source:
            out['gyro_noise_std'] = _entry(density_rad*(SAMPLE_RATE_HZ/2.)**.5, 'rad/s', 'gyro per-sample noise', status='DERIVED',
                                          formula='σ = N · √(fs/2), fs = 100 Hz', inputs=[source[0]],
                                          note='white noise per sample at the fixed 100 Hz scheduler (Nyquist bandwidth); ' + source[1] + '; worst axis')
        acc = _max_axis(record, 'accel noise density', 'accelerometer noise density', units=('µg/√Hz', 'ug/√Hz', 'mg/√Hz', 'm/s²/√Hz'))
        source = None
        if acc:
            density = acc[0]*{'µg/√Hz': 9.80665e-6, 'ug/√Hz': 9.80665e-6, 'mg/√Hz': 9.80665e-3}.get(acc[1], 1.)
            source = (acc[2], acc[1] + ' → m/s²/√Hz')
        else:
            vrw = _max_axis(record, 'velocity random walk', units=('m/s/√h',))
            if vrw:
                density = vrw[0]/60.; source = (vrw[2], 'N = VRW/60 (m/s/√h → m/s²/√Hz)')
        if source:
            out['accelerometer_noise_std'] = _entry(density*(SAMPLE_RATE_HZ/2.)**.5, 'm/s²', 'accelerometer per-sample noise', status='DERIVED',
                                                   formula='σ = N · √(fs/2), fs = 100 Hz', inputs=[source[0]],
                                                   note='white noise per sample at the fixed 100 Hz scheduler; ' + source[1] + '; worst axis')
        if out:
            out['tilt_filter_time_s'] = _entry(TILT_FILTER_FIXTURE_S, 's', 'MarineSat tilt observer time constant', status='MODEL SETTING',
                                              note='complementary tilt-filter time constant of the existing IMU observer (catalog fixture value); '
                                                   'a MarineSat model setting, not a product property')
    elif t == 'ENCODER':
        hit = _find(record, 'positions per revolution', 'counts per rev', units=('counts/rev',))
        if hit: out['counts_per_revolution'] = _entry(hit[0], 'counts/rev', hit[2])
        acc = _find(record, 'system accuracy', units=('arcsec', '″', '"', 'arc s'))
        if acc:
            out['noise_std_rad'] = _entry(acc[0]/3600.*_PI/180./3.**.5, 'rad', 'angle noise from system accuracy', status='DERIVED',
                                         formula='σ = a / √3 (±a treated as a rectangular error band)', inputs=[acc[2]],
                                         note='systematic accuracy band treated as white noise (DERIVED, different error class: the datasheet '
                                              'states a repeatable position-dependent error, the model draws an independent sample per step)')
    elif t == 'CURRENT SENSOR':
        hit = _find(record, 'measuring range', 'current range', units=('A',))
        if hit: out['range_A'] = _entry(hit[0], 'A', hit[2])
        sens = None
        hit = _find(record, 'sensitivity', units=('mV/A',))
        if hit: sens = (hit[0]*1e-3, hit[2])
        if sens is None:
            per = _find(record, 'output voltage per ipn', units=('V/IPN',)); ipn = _find(record, 'nominal current', units=('A',))
            if per and ipn and ipn[0] > 0: sens = (per[0]/ipn[0], per[2] + ' ÷ ' + ipn[2])
        if sens is None:
            at = _find(record, 'output voltage at ipn', units=('V',)); ipn = _find(record, 'nominal current', units=('A',))
            if at and ipn and ipn[0] > 0: sens = (at[0]/ipn[0], at[2] + ' ÷ ' + ipn[2])
        off = _find(record, 'offset voltage typ', units=('mV',)) or _find(record, 'offset voltage', units=('mV',))
        if sens and off:
            out['bias_A'] = _entry(off[0]*1e-3/sens[0], 'A', 'offset referred to the primary current', status='DERIVED',
                                  formula='bias = VOE / S', inputs=[off[2], sens[1]],
                                  note='electrical offset voltage divided by the sensitivity; typical (3σ) value when stated, else the maximum; used as a fixed bias '
                                       'of ASSUMED positive sign (the datasheet states ±VOE; the model has one signed bias, +VOE/S taken)')
        rms = _find(record, 'noise input-referred rms', units=('mA', 'A'))
        if rms:
            out['noise_std_A'] = _entry(rms[0]*(1e-3 if rms[1] == 'mA' else 1.), 'A', rms[2], note='stated rms noise (bandwidth condition on the datasheet row)')
        elif sens:
            pp = _find(record, 'output noise peak-to-peak', units=('mVpp',))
            if pp:
                out['noise_std_A'] = _entry(pp[0]*1e-3/6./sens[0], 'A', 'noise from peak-to-peak output noise', status='DERIVED',
                                           formula='σ = Vpp / (6 · S)', inputs=[pp[2], sens[1]],
                                           note='peak-to-peak taken as ±3σ (Gaussian), divided by the sensitivity')
    return out


def speed_constant_row(record):
    """Datasheet speed / back-EMF constant row as printed: (value, unit, label); None when absent."""
    return _find(record, 'speed constant', units=('rpm/V',)) or _find(record, 'back emf constant', units=('Vrms/kRPM',))


def reciprocity_delta(inputs):
    """Relative difference (Kt − Ke_datasheet)/Ke_datasheet of the two independent datasheet rows; None without both."""
    if 'Kt' not in inputs or 'Ke' not in inputs or not inputs['Ke']['value']:
        return None
    return (inputs['Kt']['value'] - inputs['Ke']['value'])/inputs['Ke']['value']


def reciprocity_note(inputs):
    """Text of the Ke = Kt binding decision for a DC motor record (empty when Kt or the datasheet Ke row is missing)."""
    delta = reciprocity_delta(inputs)
    if delta is None:
        return ''
    return (f"executable Ke bound = Kt = {inputs['Kt']['value']:.6g} V s/rad (reciprocity axiom of the DC model); datasheet row "
            f"'{inputs['Ke']['label']}' gives {inputs['Ke']['value']:.6g} V s/rad, Δ = {100*delta:+.2f} % relative to the datasheet value")


MECHANICAL_ASSUMPTION = 'ASSUMED compatible with fixture seat (envelope check only; no mounting-pattern data)'
SIGNAL_NOTE = 'MODEL INTERFACE: in-process SI samples at the fixed 100 Hz scheduler (not a product bus or protocol)'


def interface_notes(definition):
    """Honest status lines for the interface checks of a real (or operator-edited real) product definition:
    the MECHANICAL semantics equal the fixture seat only so that the envelope gate can run; nothing about the
    product's mounting pattern is known. Empty for synthetic fixtures."""
    params = {p.key: p for p in definition.parameter_set.parameters}
    if 'mechanical_interface_status' not in params:
        return []
    lines = []
    for i in definition.interfaces:
        if i.kind == 'MECHANICAL':
            lines.append(f'MECHANICAL:{i.name}: {params["mechanical_interface_status"].value}')
        elif i.kind == 'SIGNAL':
            lines.append(f'SIGNAL:{i.name}: {SIGNAL_NOTE}')
        elif i.kind == 'ELECTRICAL':
            lines.append(f'ELECTRICAL:{i.name}: ' + ('range from the datasheet voltage / current rows (0–{:g} V, {:g} A)'.format(i.maximum_voltage_V, i.required_current_A)
                                                     if i.semantics and i.maximum_voltage_V is not None and i.required_current_A is not None
                                                     else 'UNKNOWN (no verified voltage / current rows; never inferred as compatible)'))
    return lines


def verified_inputs(record):
    """Compatibility view of binding_inputs: {model_key: (SI value, label)}; derived labels carry their formula."""
    return {k: (e['value'], e['label'] + (f" · {e['status']}: {e['formula']}" if e['status'] == 'DERIVED' else
                                          (' · MODEL SETTING' if e['status'] == 'MODEL SETTING' else '')))
            for k, e in binding_inputs(record).items()}


MOTOR_RANGE = {'R': (1, 10, 'ohm'), 'L': (.02, .2, 'H'), 'Kt': (.1, .4, 'N m/A'), 'Ke': (.1, .4, 'V s/rad'), 'J_rotor': (.0005, .004, 'kg m²'),
               'B': (0, .02, 'N m s/rad'), 'voltage_limit': (12, 48, 'V'), 'current_limit': (.5, 6, 'A'), 'speed_limit': (10, 60, 'rad/s')}
GEARBOX_RANGE = {'ratio': (5, 20, '1')}


def range_check(record, inputs):
    """Every bounded input against the executable model's safe binding range (components.binding, protected scientific contract):
    [dict(key, value, lo, hi, unit, inside, reciprocity)] in MOTOR_RANGE / GEARBOX_RANGE order (inputs present only)."""
    bounds = {'MOTOR': MOTOR_RANGE, 'GEARBOX': GEARBOX_RANGE}.get(record.component_type, {})
    values = {k: e['value'] for k, e in inputs.items()}
    if record.component_type == 'MOTOR' and reciprocity_delta(inputs) is not None:
        values['Ke'] = values['Kt']            # the bound Ke is Kt (reciprocity axiom); the datasheet row stays as metadata
    return [dict(key=key, value=values[key], lo=lo, hi=hi, unit=unit, inside=lo <= values[key] <= hi,
                 reciprocity=key == 'Ke' and values[key] != inputs[key]['value'])
            for key, (lo, hi, unit) in bounds.items() if key in values]


def range_violations(record, inputs):
    """Inputs outside the executable model's safe binding range (components.binding, protected scientific contract)."""
    return [f"{c['key']} = {c['value']:.4g} {c['unit']}" + (' (bound = Kt by reciprocity)' if c['reciprocity'] else '')
            + f" outside the executable model's safe range {c['lo']}–{c['hi']} {c['unit']}" for c in range_check(record, inputs) if not c['inside']]


def eligibility(record):
    """Classify one real product against the existing executable model (classify(), catalog install path) and attach THE capability /
    evidence result of drive_design.capability (result['capability']: state, per-field provenance, reasons — the same function DRIVE
    DESIGN reads). For a motor or gearbox the reason ends with that capability, so the library card names the state DRIVE DESIGN uses
    and why the catalog path differs (gap G-030). The A/B/C/D class itself stays the catalog-install class."""
    info = classify(record)
    from marine_sat_sim.drive_design.capability import capability
    cap = capability(record, eligibility_info=info)
    info['capability'] = cap
    if record.component_type in ('MOTOR', 'GEARBOX'):
        info['reason'] = info['reason'] + ' · CAPABILITY ' + cap['summary']
    return info


def classify(record):
    """Classify one real product against the existing executable model (see module notes), catalog install path only.
    Returns dict(cls, label, required, verified, missing, derived, model_settings, range_violations, reason)."""
    from marine_sat_sim.components.catalog import MOTOR, ENCODER, IMU, CURRENT
    t = record.component_type
    required = {'MOTOR': list(MOTOR), 'GEARBOX': ['ratio'], 'ENCODER': list(ENCODER), 'IMU': list(IMU),
                'CURRENT SENSOR': list(CURRENT)}.get(t)
    base = dict(required=required or [], verified={}, missing=[], derived=[], model_settings=[], range_violations=[], inputs={})
    if required is None:
        reason = {'ANTENNA': 'MarineSat has no executable dish/antenna component model (geometry, inertia and RF are fixed '
                             'project inputs); datasheet shown for reference, no RF simulation implied.',
                  'WIND SENSOR': 'MarineSat has no wind-sensor measurement model; the mast instrument is a representative '
                                 'visual of the scenario TRUE WIND.',
                  'INCLINOMETER': 'MarineSat has no inclinometer measurement model.'}.get(t, 'No executable model for this family.')
        cls = 'C' if t == 'ANTENNA' else 'D'
        return dict(cls=cls, label=ELIGIBILITY_LABELS[cls], reason=reason, **base)
    inputs = binding_inputs(record); verified = verified_inputs(record)
    missing = [k for k in required if k not in inputs]
    derived = [k for k, e in inputs.items() if e['status'] == 'DERIVED']
    settings = [k for k, e in inputs.items() if e['status'] == 'MODEL SETTING']
    base.update(verified=verified, missing=missing, derived=derived, model_settings=settings, inputs=inputs)
    if t == 'MOTOR':
        base['reciprocity'] = reciprocity_note(inputs)
    notes = [f'{k}: {_SOFTWARE[k]}' for k in missing if k in _SOFTWARE]
    if t == 'MOTOR' and 'B' in missing:
        notes.append('B (viscous damping) is not a datasheet quantity; it is derived only when no-load current, no-load speed and Kt are stated.')
    if t == 'ENCODER' and 'noise_std_rad' in missing:
        notes.append('noise_std_rad is derived from the stated system accuracy; the official product page does not state it.')
    if t == 'CURRENT SENSOR' and ('bias_A' in missing or 'noise_std_A' in missing):
        notes.append('bias_A / noise_std_A come from the stated offset voltage, sensitivity and rms / peak-to-peak noise rows.')
    if missing:
        cls = 'B' if inputs else 'C'
        reason = 'Missing executable parameters: ' + ', '.join(missing) + ('. ' + ' '.join(notes) if notes else '')
        return dict(cls=cls, label=ELIGIBILITY_LABELS[cls], reason=reason, **base)
    checks = range_check(record, inputs); base['range_checks'] = checks
    violations = range_violations(record, inputs); base['range_violations'] = violations
    if violations:
        reason = ('All required inputs are verified/derived, but outside the executable model\'s safe binding range '
                  '(components.binding, protected): ' + '; '.join(violations) + '.')
        return dict(cls='C', label=ELIGIBILITY_LABELS['C'], reason=reason, **base)
    try:
        from marine_sat_sim.components.binding import validate_definition
        definition = model_bound_definition(record, verified); validate_definition(definition)
    except ValueError as exc:
        text = str(exc)
        if 'Kt' in text and 'Ke' in text:        # the DC model's reciprocity axiom, named instead of an unexplained rejection
            text = 'reciprocity failure (the DC motor model requires Kt = Ke): ' + text + (' · ' + base['reciprocity'] if base.get('reciprocity') else '')
        return dict(cls='C', label=ELIGIBILITY_LABELS['C'], reason='All required inputs verified, but the executable model rejects them: ' + text, **base)
    mechanical = slot_check(definition)
    if mechanical:
        base['mechanical'] = mechanical
        return dict(cls='B', label=ELIGIBILITY_LABELS['B'], reason='Executable inputs complete, but the slot check is not satisfied: ' + '; '.join(mechanical), **base)
    how = ('verified datasheet values' if not derived and not settings else
           'verified datasheet values' + (' + derived: ' + ', '.join(derived) if derived else '') + (' + model settings: ' + ', '.join(settings) if settings else ''))
    return dict(cls='A', label=ELIGIBILITY_LABELS['A'], reason='All required executable inputs are ' + how + ', accepted by the existing model.', **base)


def official_dimensions_m(record, extra=None):
    """(L, W, H) in metres from the datasheet dimensions / package row or the bindings envelope; None if absent."""
    import re
    extra = extra or {}
    if extra.get('envelope_m'):
        return tuple(float(v) for v in extra['envelope_m'])
    for key, p in record.parameters.items():
        label = (getattr(p, 'label', '') or key).lower()
        if ('dimension' in label or 'package' in label or 'size' in label) and isinstance(p.value, str) and p.unit in ('mm', 'cm', 'm'):
            nums = [float(x) for x in re.findall(r'\d+(?:\.\d+)?', p.value)[:3]]
            if len(nums) == 3 and all(n > 0 for n in nums):
                scale = {'mm': 1e-3, 'cm': 1e-2}.get(p.unit, 1.)
                return tuple(n*scale for n in nums)
    return None


def official_mass_kg(record, extra=None):
    extra = extra or {}
    if extra.get('mass_kg'):
        return float(extra['mass_kg'])
    for key, p in record.parameters.items():
        label = (getattr(p, 'label', '') or key).lower()
        if ('mass' in label or 'weight' in label) and _num(p.value) is not None and p.unit in ('g', 'kg'):
            return _num(p.value)*(1e-3 if p.unit == 'g' else 1.)
    return None


def representative_display_size(dims):
    """Generic housing proportions follow the official envelope; the overall size stays representative
    (the service housings are deliberately larger than life so they can be selected in the 3D view)."""
    if not dims:
        return None
    m = max(dims)
    return tuple(.25*max(d/m, .3) for d in dims)


def slot_check(definition):
    """Family-slot compatibility of a model-bound definition (envelope / mass / interfaces); [] when installable."""
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.components.bench import compatibility
    a = assembly_for(new_project())
    slot = next((a.slots[i.slot_id] for i in a.instances.values() if definition.category in a.slots[i.slot_id].allowed_categories), None)
    if slot is None:
        return ['no installation slot for this family']
    result = compatibility(definition, slot)
    if result.state in ('COMPATIBLE', 'CONDITIONALLY COMPATIBLE'):
        return []
    return [f'{k}: {v}' + (' (mechanical envelope not stated in the readable official source)' if k == 'envelope' and v == 'UNKNOWN' else '')
            for k, v in result.checks.items() if v not in ('COMPATIBLE', 'CONDITIONALLY COMPATIBLE')]


def _bindings():
    try:
        return json.loads(BINDINGS_PATH.read_text(encoding='utf-8'))['records']
    except FileNotFoundError:
        return {}


def model_bound_definition(record, verified=None):
    """ComponentDefinition for a category-A real product: verified inputs PHYSICS-ACTIVE, every
    other datasheet value METADATA-ONLY with its provenance. Representative geometry only."""
    from marine_sat_sim.components.catalog import interface
    from marine_sat_sim.components.models import (Category, ComponentDefinition, ComponentParameter, Documentation,
                                                  ParameterSet, Provenance, VisualAsset)
    verified = verified if verified is not None else verified_inputs(record)
    url = record.provenance.source_url_or_reference
    extra = _bindings().get(record.component_id, {})
    source = Provenance(origin='MANUFACTURER SPECIFIED', source=record.provenance.source_name, source_url_or_reference=url,
                        uncertainty='Datasheet value; physical validation NOT PERFORMED')
    category = Category(record.component_type)
    from marine_sat_sim.components.catalog import MOTOR, ENCODER, IMU, CURRENT
    units = {**{k: u for k, (_, u) in {**MOTOR, **ENCODER, **IMU, **CURRENT}.items()}, 'ratio': '1'}
    inputs = binding_inputs(record); params = []; bound = {}
    reciprocity = reciprocity_note(inputs) if record.component_type == 'MOTOR' else ''
    for key, (value, label) in verified.items():
        entry = inputs.get(key, {}); status = entry.get('status', 'VERIFIED')
        if key == 'Ke' and reciprocity:
            # Reciprocity Kt = Ke is an axiom of the executable DC model: Ke is bound DERIVED = Kt, the datasheet speed
            # constant stays visible as ds_speed_constant and the Δ% between the two rows is recorded (A4-02).
            value = inputs['Kt']['value']; status = 'DERIVED'
            entry = dict(entry, formula='Ke = Kt (reciprocity axiom of the DC motor model)', inputs=[inputs['Kt']['label']],
                         note=reciprocity + '; the datasheet row is kept as ds_speed_constant (METADATA-ONLY)')
        bound[key] = (value, status)
        if status == 'DERIVED':
            prov = Provenance(origin='IDENTIFIED', source='DERIVED FROM MANUFACTURER DATA: ' + entry['formula'] + ' · inputs: ' + ', '.join(entry['inputs'])
                              + (' · ' + entry['note'] if entry.get('note') else ''), source_url_or_reference=url,
                              uncertainty='Derived from datasheet values with the stated formula; not manufacturer-stated; physical validation NOT PERFORMED')
            desc = f"DERIVED ({entry['formula']}) from {', '.join(entry['inputs'])}; drives the existing model"
        elif status == 'MODEL SETTING' and entry.get('inputs'):
            prov = Provenance(origin='IDENTIFIED', source='MARINESAT MODEL SETTING: ' + entry.get('note', '') + ' · ' + entry.get('formula', '')
                              + ' · inputs: ' + ', '.join(entry['inputs']), source_url_or_reference=url,
                              uncertainty='Drive policy set-point taken from a datasheet value; not a product property; physical validation NOT PERFORMED')
            desc = f"MODEL SETTING ({entry['formula']}) from {', '.join(entry['inputs'])}; a MarineSat drive policy, not a product property"
        elif status == 'MODEL SETTING':
            prov = Provenance(origin='SYNTHETIC', source='MARINESAT MODEL SETTING: ' + entry.get('note', ''),
                              uncertainty='Model parameter of the existing observer, not a product property')
            desc = f"MODEL SETTING ({entry['label']}); not a product property"
        else:
            prov = source; desc = f'Verified datasheet value ({entry.get("label", label)}'+(f"; {entry['note']}" if entry.get('note') else '')+'); drives the existing model'
        params.append(ComponentParameter(key=key, value=value, unit=units.get(key, '1'), effect='PHYSICS-ACTIVE', binding=f'{category.value}.{key}',
                                         description=desc, provenance=prov))
    if reciprocity:
        row = speed_constant_row(record)
        if row:
            params.append(ComponentParameter(key='ds_speed_constant', value=row[0], unit=row[1], effect='METADATA-ONLY',
                                             description=f'{row[2]} · datasheet value; NOT bound (executable Ke = Kt by the reciprocity axiom; {reciprocity})',
                                             provenance=source))
    params.append(ComponentParameter(key='mechanical_interface_status', value=MECHANICAL_ASSUMPTION, unit='1', effect='METADATA-ONLY',
                                     description='Mechanical interface status · MarineSat assumption, not a datasheet value: the interface semantics equal '
                                                 'the fixture seat only so that the envelope gate can run; no mounting-pattern data is verified',
                                     provenance=Provenance(origin='SYNTHETIC', source='MARINESAT ASSUMPTION: ' + MECHANICAL_ASSUMPTION,
                                                           uncertainty='Mounting pattern, fastener pattern and shaft fit UNKNOWN')))
    used = {e['label'] for e in inputs.values()} | {label for _, label in verified.values()}
    for key, p in record.parameters.items():
        label = getattr(p, 'label', '') or key
        if label in used or p.value is None or 'ds_'+key[:40] in {q.key for q in params}:
            continue
        params.append(ComponentParameter(key='ds_'+key[:40], value=p.value, unit=p.unit or '1', effect='METADATA-ONLY',
                                         description=f'{label} · datasheet value, NOT modeled by MarineSat', provenance=source))
    for item in extra.get('specs', []):
        if 'ds_'+item['key'] in {q.key for q in params}:
            continue
        params.append(ComponentParameter(key='ds_'+item['key'], value=item['value'], unit=item['unit'], effect='METADATA-ONLY',
                                         description=f"{item['label']} · datasheet value, NOT modeled by MarineSat",
                                         provenance=Provenance(origin='MANUFACTURER SPECIFIED', source=extra.get('source_name', record.provenance.source_name),
                                                               source_url_or_reference=extra.get('source_url', url),
                                                               uncertainty='Datasheet value; physical validation NOT PERFORMED')))
    dims = official_dimensions_m(record, extra); display = representative_display_size(dims)
    envelope = tuple(extra['envelope_m']) if extra.get('envelope_m') else dims
    mass = official_mass_kg(record, extra)
    template = {'GEARBOX': 'gearbox', 'MOTOR': 'motor'}.get(record.component_type, 'sensor')
    physics = {'GEARBOX': 'existing lossless coupled gears', 'MOTOR': 'existing coupled DC motor', 'IMU': 'existing complementary IMU',
               'ENCODER': 'existing sampled absolute encoder', 'CURRENT SENSOR': 'existing sampled current sensor'}[record.component_type]
    # Interfaces (A4-03): the ELECTRICAL range of a real motor comes from its verified voltage / current rows, or stays UNKNOWN
    # (semantics None is never inferred as compatible). The MECHANICAL semantics keep the fixture seat so that the envelope gate
    # can run; that this is an assumption is recorded on the definition (mechanical_interface_status) and shown by the GUI.
    interfaces = interface(category)
    for i in interfaces:
        if i.kind == 'ELECTRICAL':
            if 'voltage_limit' in bound and 'current_limit' in bound:
                i.minimum_voltage_V = 0.; i.maximum_voltage_V = float(bound['voltage_limit'][0]); i.required_current_A = float(bound['current_limit'][0])
            else:
                i.semantics = None; i.minimum_voltage_V = None; i.maximum_voltage_V = None; i.required_current_A = None
    return ComponentDefinition(
        id='real.'+record.component_id, name=f'{record.manufacturer} {record.model}'+(f' · {record.part_number}' if record.part_number else ''),
        category=category, manufacturer=record.manufacturer, model_number=record.model, part_number=record.part_number,
        description=('REAL-WORLD PRODUCT · MODEL-BOUND. Inputs: ' + ', '.join(f"{k}={v:g} ({status})" for k, (v, status) in bound.items())
                     + '. The existing model is ' + physics + '; other datasheet values are shown, not modeled. Mechanical interface: ' + MECHANICAL_ASSUMPTION + '.'),
        physics_model=physics, parameter_set=ParameterSet(id='real.'+record.component_id+'.parameters', parameters=params),
        interfaces=interfaces, envelope_m=envelope, housing_mass_kg=mass,
        visual=VisualAsset(template=template, color=extra.get('color', '#9a7f4f'), **({'display_size_m': display} if display else {}),
                           source=('REPRESENTATIVE GEOMETRY · project-original generic housing; proportions from the official envelope '
                                   f'{dims[0]*1e3:.1f} × {dims[1]*1e3:.1f} × {dims[2]*1e3:.1f} mm, overall size representative; NOT OEM CAD'
                                   if dims else 'REPRESENTATIVE GEOMETRY · project-original generic housing (not drawn to the datasheet envelope; NOT OEM CAD)')),
        documentation=[Documentation(kind='DATASHEET', reference=url, revision=record.provenance.revision_date)]
        + ([Documentation(kind='DATASHEET', reference=extra['source_url'])] if extra.get('source_url') and extra['source_url'] != url else []),
        provenance=source, tags=['real-world', 'manufacturer datasheet', 'MODEL-BOUND', record.manufacturer or ''])


def real_records(catalog=None):
    """Every real manufacturer product: the original evidence library plus the extension."""
    from marine_sat_sim.components.catalog import generic_catalog
    from marine_sat_sim.components.library import load_library
    base = load_library(catalog or generic_catalog())
    records = {k: r for k, r in base.items() if r.collection == 'MANUFACTURER COMPONENTS'}
    records.update(load_extension(base))
    _apply_verification(records, load_verification())
    return records


def real_definitions(records=None):
    """Category-A products as installable ComponentDefinitions (keyed by definition id)."""
    records = records if records is not None else real_records()
    out = {}
    for record in records.values():
        result = eligibility(record)
        if result['cls'] == 'A':
            d = model_bound_definition(record, result['verified']); out[d.id] = d
    return out


def library_summary(records=None):
    records = records if records is not None else real_records()
    counts = {c: 0 for c in 'ABCD'}; by_type = {}
    for record in records.values():
        cls = eligibility(record)['cls']; counts[cls] += 1
        by_type.setdefault(record.component_type, []).append((record.component_id, cls))
    return dict(total=len(records), counts=counts, by_type=by_type)
