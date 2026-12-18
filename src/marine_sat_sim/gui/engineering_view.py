"""Engineering presentation helpers (UI only): provenance labels, unit-bearing interface tables, readable records instead of raw JSON, and what a run's
manifest says ran. Nothing here computes physics or hides a field: a missing value reads UNKNOWN, a hash is written in full."""
UNKNOWN = 'UNKNOWN'
LEGEND = ('Provenance: VERIFIED datasheet / measured value · DERIVED formula on verified values · ASSUMED user claim, model setting or stated assumption · '
          'SYNTHETIC fixture value, not a product property · UNKNOWN not provided, never filled')
INTERFACE_HEADERS = ['Kind', 'Name', 'Semantics', 'V min [V]', 'V max [V]', 'I required [A]', 'Protocol']
DRIVE_ROLES = ('az_motor', 'el_motor', 'gearbox')
NO_RUN, NOT_RECORDED = 'NO RUN RECORDED', 'NOT RECORDED IN MANIFEST'


def provenance_label(parameter):
    """VERIFIED / DERIVED / ASSUMED / SYNTHETIC / UNKNOWN of one component parameter, from its value and provenance."""
    if parameter.value is None:
        return UNKNOWN
    origin, source = parameter.provenance.origin, parameter.provenance.source or ''
    if 'MODEL SETTING' in source:
        return 'ASSUMED'
    if origin == 'SYNTHETIC':
        return 'SYNTHETIC'
    if origin in ('IDENTIFIED', 'CALIBRATED') or source.startswith('DERIVED'):
        return 'DERIVED'
    if origin in ('MANUFACTURER SPECIFIED', 'MEASURED', 'VALIDATED'):
        return 'VERIFIED'
    return 'ASSUMED'


def show(value):
    """A value as text: None reads UNKNOWN, numbers keep 10 significant digits, everything else is its own text."""
    if value is None:
        return UNKNOWN
    if isinstance(value, bool):
        return 'yes' if value else 'no'
    if isinstance(value, float):
        return f'{value:.10g}'
    return str(value)


def interface_rows(definition):
    """One row per interface of the definition, in INTERFACE_HEADERS order; an absent field reads UNKNOWN (or 'no communication model' for a protocol)."""
    return [[i.kind, i.name, show(i.semantics), show(i.minimum_voltage_V), show(i.maximum_voltage_V), show(i.required_current_A),
             i.protocol or 'No communication model'] for i in definition.interfaces]


def readable(value, indent=0):
    """A nested record as 'key: value' lines (None reads UNKNOWN); every field of the record is kept."""
    pad = '  ' * indent
    if isinstance(value, dict):
        lines = []
        for key, item in value.items():
            if isinstance(item, (dict, list, tuple)) and item:
                lines.append(f'{pad}{key}:'); lines.extend(readable(item, indent + 1))
            else:
                lines.append(f'{pad}{key}: ' + ('none' if isinstance(item, (dict, list, tuple)) else show(item)))
        return lines
    if isinstance(value, (list, tuple)):
        if all(not isinstance(item, (dict, list, tuple)) for item in value):
            return [pad + ', '.join(show(item) for item in value)]
        lines = []
        for number, item in enumerate(value, 1):
            lines.append(f'{pad}[{number}]'); lines.extend(readable(item, indent + 1))
        return lines
    return [pad + show(value)]


def readable_text(value):
    return '\n'.join(readable(value))


def model_text(model):
    """A pydantic model as readable lines."""
    return readable_text(model.model_dump(mode='json'))


BASELINE_FIXTURES = {'synthetic.baseline.motor': 'generic.motor.baseline', 'synthetic.baseline.gearbox': 'generic.gearbox.10'}   # what a manifest names a project without installed components: the catalog's default definitions run as these


def _ids(ran):
    values = ran.values() if isinstance(ran, dict) else [ran]
    return {BASELINE_FIXTURES.get(str(v), str(v)).removeprefix('real.') for v in values if v is not None}


def run_activity(main, role, definition):
    """(word, text): is this installed component what the run of the manifest ran. The answer comes from the record of the run (active run's manifest,
    else the project's last run record), never from the widgets. word: YES / NO / NOT RECORDED IN MANIFEST / NO RUN RECORDED."""
    from .run_gate import LAST_RUN_KEY, REPLAY
    run = getattr(main, 'active_run', None)
    state = getattr(run, 'state', None)
    record = getattr(run, 'manifest', None)
    record = record.to_dict() if hasattr(record, 'to_dict') else record
    origin = 'the active run'
    if record is None and state != REPLAY:
        record = (getattr(getattr(main, 'project', None), 'display', None) or {}).get(LAST_RUN_KEY)
        origin = 'the last recorded run'
    if not isinstance(record, dict):
        return NO_RUN, 'ACTIVE IN CURRENT RUN: ' + NO_RUN + (' (a replay is on screen: no manifest)' if state == REPLAY else '')
    info = record.get('run') or {}
    stated = info.get('status') or state or UNKNOWN
    named = f"{origin} ({stated}) · manifest {record.get('manifest_id') or UNKNOWN} · run {info.get('run_id') or 'NOT RECORDED YET'}"
    drive = record.get('drive') or {}
    if role not in DRIVE_ROLES:
        return NOT_RECORDED, f'ACTIVE IN CURRENT RUN: {NOT_RECORDED} — the manifest of {named} records the drive (AZ / EL motor, gearbox) only, not a {role}.'
    ran = drive.get(role)
    if ran is None:
        return NOT_RECORDED, f'ACTIVE IN CURRENT RUN: {NOT_RECORDED} — the manifest of {named} has no {role} entry.'
    source = drive.get('source') or UNKNOWN
    if definition.id.removeprefix('real.') in _ids(ran):
        return 'YES', f'ACTIVE IN CURRENT RUN: YES — the manifest of {named} records this component as {role} ({show(ran)}; drive source {source}).'
    return 'NO', (f'ACTIVE IN CURRENT RUN: NO — the manifest of {named} records {role} = {show(ran)} (drive source {source}); '
                  f'this installed component ({definition.id}) did not run.')


def lifecycle_lines(main, role, definition, instance):
    """The states of one installed component: capability (drive_design.capability rule), project installation, run activity (manifest)."""
    from .replacement_capability import capability_state
    state, why = capability_state(definition)
    word, text = run_activity(main, role, definition)
    return [f'CAPABILITY: {state or "NOT EVALUATED"}' + (f' — {why}' if why else ''),
            f'INSTALLED: yes — instance {instance.id} in slot {instance.slot_id} of the open project',
            text], word
