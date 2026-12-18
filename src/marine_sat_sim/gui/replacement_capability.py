"""UI capability inventory of existing adapters; does not change the solver.

Words. The capability of a part is drive_design.capability's, the one rule of every surface (G-030): EXECUTABLE / MODEL-BOUND / PARTIALLY VERIFIED /
REFERENCE ONLY, with its first reason. A real product (definition id 'real.<library id>') reads capability() of its library record; a synthetic research
variant runs on fixture values and reads EXECUTABLE with that said; a part the catalog path cannot install reads REFERENCE ONLY with why. INSTALLABLE is
the catalog path's own question (a supported executable family whose values components.binding.validate_definition accepts), named as such and never
used as a capability state: an installable product can still be MODEL-BOUND or PARTIALLY VERIFIED.
"""
from marine_sat_sim.components.catalog import generic_catalog
from marine_sat_sim.components.binding import validate_definition
from marine_sat_sim.drive_design import capability as part_capability

EXECUTABLE_CATEGORIES = {'MOTOR', 'GEARBOX', 'ENCODER', 'IMU', 'CURRENT SENSOR'}
REAL_PREFIX = 'real.'
INSTALLABLE = 'INSTALLABLE'
NOT_EXECUTABLE = part_capability.REFERENCE_ONLY + ' / MODEL NOT EXECUTABLE'
INVALID_PARAMETERS = part_capability.REFERENCE_ONLY + ' / INVALID PARAMETERS (the executable model rejects the values)'
SYNTHETIC_NOTE = 'SYNTHETIC RESEARCH VARIANT: fixture values, not a product'
NOT_EVALUATED = 'CAPABILITY NOT EVALUATED (no library record for this definition)'
GEAR_NOTE = 'LIMITED MODEL: shared ideal lossless ratio'


def _installable(definition):
    """(True, None) when the catalog path can install the definition, else (False, why) in the capability vocabulary."""
    templates = generic_catalog().definitions.values()
    supported = any(d.category == definition.category and d.physics_model == definition.physics_model for d in templates)
    if definition.category not in EXECUTABLE_CATEGORIES or not supported:
        return False, NOT_EXECUTABLE
    try:
        validate_definition(definition)
    except ValueError:
        return False, INVALID_PARAMETERS
    return True, None


def capability_state(definition):
    """(state, first reason or None): drive_design.capability of a real product, EXECUTABLE for a synthetic variant (fixture values), REFERENCE ONLY for
    a part the catalog path cannot install; state None when a real definition has no library record to judge it by."""
    ok, why = _installable(definition)
    if not ok:
        return part_capability.REFERENCE_ONLY, why
    if not definition.id.startswith(REAL_PREFIX):
        return part_capability.EXECUTABLE, SYNTHETIC_NOTE
    try:
        result = part_capability.capability(definition.id[len(REAL_PREFIX):])
    except (KeyError, ValueError):
        return None, NOT_EVALUATED
    return result['state'], (result['reasons'][0] if result['reasons'] else None)


def binding_state(definition):
    """The capability word a card shows as Binding (no reason): 'EXECUTABLE' | 'MODEL-BOUND' | … | 'REFERENCE ONLY' | NOT_EVALUATED."""
    state, why = capability_state(definition)
    return state or why


def capability(definition):
    """Card / refusal text: the refusal of a part the catalog path cannot install, else 'INSTALLABLE · <capability state>[: first reason][ · gear note]'."""
    ok, why = _installable(definition)
    if not ok:
        return why
    state, reason = capability_state(definition)
    text = f'{INSTALLABLE} · {state or NOT_EVALUATED}' + (f': {reason}' if reason and state else '')
    return text + (f' · {GEAR_NOTE}' if definition.category == 'GEARBOX' else '')


def executable(definition):
    """The catalog path can install it (not a capability state: see the module notes)."""
    return _installable(definition)[0]


def target_for_candidate(assembly, current_id, definition):
    """Keep an explicit compatible target (AZ vs EL); otherwise choose its family."""
    candidates = [i.id for i in assembly.instances.values()
                  if definition.category in assembly.slots[i.slot_id].allowed_categories]
    return current_id if current_id in candidates else (candidates[0] if candidates else None)
