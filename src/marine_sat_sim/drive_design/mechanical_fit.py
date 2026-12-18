"""Mechanical-fit honesty labels for a motor/gearbox combination (Phase-2 §34/§35). Labels only: nothing here
feeds the solver, the scene geometry or any export column.

Four distinct states, never merged:
  VISUALLY SEATED          the 3D parts touch / the generated adapter ring closes the visual gap (presentation)
  SEMANTICALLY ATTACHED    the component graph has a motor-gearbox edge (attachment_state; model topology)
  MECHANICAL FIT VERIFIED  every interface check below is backed by real mounting/envelope data
  MECHANICAL FIT UNKNOWN   anything else (the default for every real product here)

A generated adapter ring solves VISUAL support only; it proves none of: bolt pattern, shaft diameter, keyway,
bearing load, housing clearance, thermal clearance, structural strength. Cables / connectors / fasteners / service
clearance are likewise UNKNOWN without product interface data.

CONSTANTS: none (no numeric thresholds; the module only reports which data exists).
"""
from __future__ import annotations

VISUALLY_SEATED = 'VISUALLY SEATED'
SEMANTICALLY_ATTACHED = 'SEMANTICALLY ATTACHED'
FIT_VERIFIED = 'MECHANICAL FIT VERIFIED'
FIT_UNKNOWN = 'MECHANICAL FIT UNKNOWN'
ADAPTER_NOTE = 'generated adapter ring = visual support only (NOT an engineering fit)'

# Interface checks of §34 / §35. Each needs product interface data that the catalogue does not carry today.
CHECKS = ('bolt pattern', 'shaft diameter', 'keyway', 'bearing load', 'housing clearance', 'thermal clearance',
          'structural strength', 'cables', 'connectors', 'fasteners', 'service clearance', 'adapter ring')


ONE_SIDE = 'UNKNOWN — one side only'
BOTH_SIDES = 'VERIFIED — interface data present on both sides'


def _interface(spec):
    """Interface datum per check ({check: {'value', 'source'}}) a product record carries; the catalogue carries none today."""
    data = getattr(spec, 'interface', None)
    return data if isinstance(data, dict) else {}


def _has(datum):
    return isinstance(datum, dict) and datum.get('value') is not None and bool(datum.get('source'))


def _check_states(motor, gearbox):
    out = {}
    side_m, side_g = _interface(motor), _interface(gearbox)
    for name in CHECKS:
        if (_has(side_m.get(name)) or _has(side_g.get(name))):
            out[name] = BOTH_SIDES if _has(side_m.get(name)) and _has(side_g.get(name)) else ONE_SIDE
        elif name == 'housing clearance' and getattr(motor, 'envelope_mm', None) is not None:
            out[name] = 'UNKNOWN — motor envelope known, clearance NOT evaluated'
        elif name == 'adapter ring':
            out[name] = 'UNKNOWN — ' + ADAPTER_NOTE
        else:
            out[name] = 'UNKNOWN — no interface data in the product record'
    return out


VERIFIED_REACHABILITY = ('MECHANICAL FIT VERIFIED is unreachable by construction today: no catalogue record carries the interface data '
                         'any of the checks needs, so every pair stays MECHANICAL FIT UNKNOWN (honest default, not a finding about the pair)')
ATTACHMENT_ASSUMED = ('ASSUMED — implied by APPLY DESIGN (the role overrides bind both motors and the shared gearbox to the AZ/EL axes); '
                      'NOT read from the component graph')
ATTACHMENT_ASSUMED_STATE = SEMANTICALLY_ATTACHED + ' [ASSUMED — APPLY DESIGN ROLE OVERRIDES, NOT GRAPH EVIDENCE]'


def assess(motor, gearbox, visually_seated=None, semantically_attached=None, attachment_source=None):
    """Return the honest fit record for one motor + gearbox pair. `visually_seated` / `semantically_attached`
    come from the scene / graph when known (None = not evaluated); they never upgrade the mechanical verdict.
    `attachment_source` labels where `semantically_attached` came from (None = not stated)."""
    checks = _check_states(motor, gearbox)
    verified = all(v.startswith('VERIFIED') for v in checks.values())
    states = []
    if visually_seated:
        states.append(VISUALLY_SEATED)
    if semantically_attached:
        # an ASSUMED attachment (APPLY DESIGN role overrides) is never displayed as graph evidence (G-031)
        states.append(ATTACHMENT_ASSUMED_STATE if attachment_source == ATTACHMENT_ASSUMED else SEMANTICALLY_ATTACHED)
    states.append(FIT_VERIFIED if verified else FIT_UNKNOWN)
    return dict(verdict=FIT_VERIFIED if verified else FIT_UNKNOWN, states=states, checks=checks,
                visually_seated=visually_seated, semantically_attached=semantically_attached, adapter_note=ADAPTER_NOTE,
                unknown=[k for k, v in checks.items() if not v.startswith('VERIFIED')],
                semantically_attached_source=attachment_source if semantically_attached is not None else 'not evaluated',
                verified_reachability=VERIFIED_REACHABILITY)


def record_assessment(az_motor, el_motor, gearbox):
    """Per-axis fit record stored with a drive-design record. SEMANTICALLY ATTACHED is an explicit ASSUMPTION here (review S2-13):
    design_record() has no project / component graph, so the attachment is implied by applying the design, not read from the graph."""
    return {axis: assess(m, gearbox, semantically_attached=True, attachment_source=ATTACHMENT_ASSUMED) for axis, m in (('az', az_motor), ('el', el_motor))}


ROLE_OVERRIDE_NOT_EDGE = 'ROLE OVERRIDE, NOT GRAPH EDGE'
NO_ATTACHMENT_DATA = 'NO GRAPH EDGE, NO ROLE OVERRIDE'
_ROLE = {'az': 'az_motor', 'el': 'el_motor'}

# Attachment states read from the project graph (never assumed). The real graph holds SIGNAL edges only
# (az_motor.drive -> antenna.az_drive, antenna.joints -> gearbox.joints, ...) plus assembly parent links
# (instance.parent_instance_id); it has no motor-gearbox edge, so the default project is UNKNOWN, not attached.
ATTACHED = SEMANTICALLY_ATTACHED
ORPHAN = 'ORPHAN (NOT ATTACHED)'
WRONG_PARENT = 'WRONG PARENT'
ATTACH_UNKNOWN = 'ATTACHMENT UNKNOWN'


def _edges(project, a, b):
    graph = getattr(project, 'graph', None)
    by_id = {c.id: c.type for c in (getattr(graph, 'components', None) or ())}
    return [f'{c.source}.{c.source_port} -> {c.target}.{c.target_port}' for c in (getattr(graph, 'connections', None) or ())
            if {by_id.get(c.source, c.source), by_id.get(c.target, c.target)} == {a, b}]


def graph_edge(project, motor_role, gearbox_role='gearbox'):
    """True when the component graph carries a connection between the motor and the gearbox component (either direction)."""
    return bool(_edges(project, motor_role, gearbox_role))


def _installed(project, role):
    from marine_sat_sim.components.catalog import assembly_for
    types = {c.type: c.id for c in project.graph.components}
    try:
        return assembly_for(project).instances[types[role]].definition_id
    except (KeyError, AttributeError):
        return None


def _parent(project, role):
    from marine_sat_sim.components.catalog import assembly_for
    types = {c.type: c.id for c in project.graph.components}
    try:
        return types[role], assembly_for(project).instances[types[role]].parent_instance_id
    except (KeyError, AttributeError):
        return types.get(role), None


def attachment_state(project, motor_role, gearbox_role='gearbox'):
    """Truthful motor-gearbox attachment read from the project graph and the assembly parent links:
      SEMANTICALLY ATTACHED  a graph edge joins the motor and the gearbox AND both have an installed definition (edge cited)
      ORPHAN (NOT ATTACHED)  a component is missing from the graph / assembly, or has no assembly parent
      WRONG PARENT           motor and gearbox hang under different parents, or not under the parent the structure expects
      ATTACHMENT UNKNOWN     both sit under the same expected parent but the graph carries no motor-gearbox relation
    Returns dict(state, evidence). Co-parenting is never promoted to ATTACHED."""
    from marine_sat_sim.components.catalog import PARENT_TYPE
    ids = {c.type: c.id for c in project.graph.components}
    if motor_role not in ids or gearbox_role not in ids:
        return dict(state=ORPHAN, evidence=[f'{r} not in the component graph' for r in (motor_role, gearbox_role) if r not in ids])
    if _installed(project, motor_role) is None or _installed(project, gearbox_role) is None:
        return dict(state=ORPHAN, evidence=['no installed definition for ' + ' / '.join(r for r in (motor_role, gearbox_role) if _installed(project, r) is None)])
    edges = _edges(project, motor_role, gearbox_role)
    if edges:
        return dict(state=ATTACHED, evidence=['graph edge ' + e for e in edges])
    (_, parent_m), (_, parent_g) = _parent(project, motor_role), _parent(project, gearbox_role)
    if not parent_m or not parent_g:
        return dict(state=ORPHAN, evidence=[f'{r} has no assembly parent' for r, p in ((motor_role, parent_m), (gearbox_role, parent_g)) if not p])
    expected = {r: ids.get(PARENT_TYPE.get(r)) for r in (motor_role, gearbox_role)}
    if parent_m != parent_g or any(expected[r] is not None and p != expected[r] for r, p in ((motor_role, parent_m), (gearbox_role, parent_g))):
        return dict(state=WRONG_PARENT, evidence=[f'{motor_role} parent {parent_m}, {gearbox_role} parent {parent_g}, expected {expected[motor_role]}'])
    return dict(state=ATTACH_UNKNOWN, evidence=[f'{motor_role} and {gearbox_role} are both children of {parent_m}; '
                                                f'the graph holds no {motor_role}-{gearbox_role} edge (signal edges only)'])


def project_assessment(project, az_motor, el_motor, gearbox):
    """Per-axis fit record read from the PROJECT via attachment_state(): SEMANTICALLY ATTACHED only with a real motor-gearbox graph edge.
    Otherwise semantically_attached is False and the source says ROLE OVERRIDE, NOT GRAPH EDGE (drive design applied) or NO GRAPH EDGE,
    NO ROLE OVERRIDE; `attachment_state` / `attachment_evidence` carry ORPHAN / WRONG PARENT / ATTACHMENT UNKNOWN with the evidence.
    record_assessment() (ASSUMED attachment stored with a design record) is unchanged."""
    from marine_sat_sim.drive_design.apply import active_record
    override = bool(active_record(project))
    out = {}
    for axis, motor in (('az', az_motor), ('el', el_motor)):
        found = attachment_state(project, _ROLE[axis])
        attached = found['state'] == ATTACHED
        source = ('GRAPH EDGE ' + _ROLE[axis] + ' — gearbox + installed definitions' if attached
                  else (ROLE_OVERRIDE_NOT_EDGE if override else NO_ATTACHMENT_DATA))
        out[axis] = assess(motor, gearbox, semantically_attached=attached, attachment_source=source)
        out[axis].update(attachment_state=found['state'], attachment_evidence=found['evidence'])
    return out


GRAPH_EVIDENCE_PREFIX = 'GRAPH EDGE'      # project_assessment's source of an attachment read from the component graph


def _graph_evidence(fit):
    return str(fit.get('semantically_attached_source') or '').startswith(GRAPH_EVIDENCE_PREFIX)


def display_states(fit):
    """The states as shown. SEMANTICALLY ATTACHED reads bare only when its source is graph evidence (project_assessment); any other source, including
    a record applied before G-031 that stored the bare word with no or an older source text, reads ATTACHMENT_ASSUMED_STATE: rebuilt at display time,
    the stored record is not changed."""
    return [ATTACHMENT_ASSUMED_STATE if state == SEMANTICALLY_ATTACHED and not _graph_evidence(fit) else state for state in fit.get('states') or ()]


def project_label(fit):
    """Panel / inspector text of one project_assessment() axis."""
    state = fit.get('attachment_state')
    attached = SEMANTICALLY_ATTACHED if _graph_evidence(fit) else ATTACHMENT_ASSUMED_STATE
    attach = attached if fit['semantically_attached'] else (state if state in (ORPHAN, WRONG_PARENT, ATTACH_UNKNOWN) else 'NOT SEMANTICALLY ATTACHED')
    return f"{attach} ({fit['semantically_attached_source']}) · {short_label(fit)}"


def short_label(fit):
    """Compact HUD/panel text, e.g. 'SEMANTICALLY ATTACHED · MECHANICAL FIT UNKNOWN (12 interface checks UNKNOWN)'."""
    n = len(fit['unknown'])
    tail = f' ({n} interface checks UNKNOWN; adapter ring = visual only)' if n else ''
    return ' · '.join(display_states(fit)) + tail
