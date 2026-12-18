"""Provenance-preserving executable parameter edits (DESIGN §5.3), non-core.

The core components.service.custom_definition re-stamps EVERY parameter 'USER PROVIDED' and clears manufacturer and
documentation. edited_definition keeps per-parameter provenance and marks only the edited values:
  * edited key: Provenance(origin='USER PROVIDED', source='USER OVERRIDE of <origin> value <old> (<source>); reason: …',
    source_url_or_reference kept);
  * unedited keys: unchanged (e.g. MANUFACTURER SPECIFIED stays MANUFACTURER SPECIFIED);
  * definition: new id '<template>.override.<uuid8>', parameter-set id/revision '<rev>+override', definition-level origin
    'USER PROVIDED' with a source naming the template and its original origin (so the REAL badge,
    gui/product_assets.is_real, does not show for an edited copy), manufacturer/model/documentation kept.
The Provenance schema has no 'USER OVERRIDE' literal (components/models.py), so the override is encoded in `source`.
apply_executable_parameters_preserving installs through the UNCHANGED components.service.replace (validate_definition and the
fixture binding ranges still apply: real out-of-range values are never installed into the assembly).

CONSTANTS: none.
"""
from __future__ import annotations
import math
from marine_sat_sim.components.models import ComponentDefinition, Provenance, identity


def edited_definition(template, values, reason):
    """(new definition, edits) — `edits` maps key -> dict(old, new, old_origin, old_source). No change -> (template, {})."""
    if not reason:
        raise ValueError('an override needs a reason')
    d = template.model_copy(deep=True)
    known = {p.key for p in d.parameter_set.parameters}
    unknown = set(values) - known
    if unknown:
        raise ValueError(f'Unknown parameter keys: {sorted(unknown)}')
    edits = {}
    for p in d.parameter_set.parameters:
        if p.key in values and values[p.key] != p.value:
            edits[p.key] = dict(old=p.value, new=values[p.key], old_origin=p.provenance.origin, old_source=p.provenance.source)
            p.value = values[p.key]
            p.provenance = Provenance(origin='USER PROVIDED',
                                      source=f'USER OVERRIDE of {edits[p.key]["old_origin"]} value {edits[p.key]["old"]!r} '
                                             f'({edits[p.key]["old_source"]}); reason: {reason}',
                                      source_url_or_reference=p.provenance.source_url_or_reference,
                                      uncertainty=p.provenance.uncertainty)
    if not edits:
        return template, {}
    d.id = f'{template.id}.override.{identity()[:8]}'
    d.parameter_set.id = d.id + '.parameters'
    d.parameter_set.revision = f'{template.parameter_set.revision}+override'
    d.name = f'{template.name} [USER OVERRIDE: {", ".join(sorted(edits))}]'
    d.description = f'Derived from {template.id}; only {sorted(edits)} edited (USER OVERRIDE). ' + template.description
    d.provenance = Provenance(origin='USER PROVIDED',
                              source=(f'USER OVERRIDE of {sorted(edits)} on {template.id} (definition origin {template.provenance.origin}: '
                                      f'{template.provenance.source}); every other parameter keeps its own provenance; reason: {reason}'),
                              source_url_or_reference=template.provenance.source_url_or_reference,
                              source_document_hash=template.provenance.source_document_hash,
                              uncertainty=template.provenance.uncertainty)
    if getattr(d.category, 'value', d.category) == 'MOTOR':
        v = d.parameter_set.values()
        for i in d.interfaces:
            if i.kind == 'ELECTRICAL' and 'voltage_limit' in v and 'current_limit' in v:
                i.maximum_voltage_V = float(v['voltage_limit']); i.required_current_A = float(v['current_limit'])
    return ComponentDefinition.model_validate(d.model_dump()), edits


def apply_executable_parameters_preserving(project, instance_id, changes, reason='Operator executable parameter edit'):
    """Same refusals as components.service.apply_executable_parameters (unknown / non-physics-active / non-finite / non-integer),
    then edited_definition and the unchanged service.replace. Returns (project, edits)."""
    from marine_sat_sim.components import service
    from marine_sat_sim.components.catalog import assembly_for
    if not isinstance(changes, dict) or not changes:
        raise ValueError('No executable parameter change')
    assembly = assembly_for(project)
    if instance_id not in assembly.instances:
        raise ValueError('Unknown installed component')
    template = assembly.definitions[assembly.instances[instance_id].definition_id]
    by_key = {p.key: p for p in template.parameter_set.parameters}
    unknown = sorted(k for k in changes if k not in by_key)
    if unknown:
        raise ValueError('Unsupported parameter; not executable: ' + ', '.join(unknown))
    inactive = sorted(k for k in changes if by_key[k].effect != 'PHYSICS-ACTIVE')
    if inactive:
        raise ValueError('Parameter is not executable: ' + ', '.join(inactive))
    values = {}
    for key, raw in changes.items():
        current = by_key[key].value
        if isinstance(current, bool) or not isinstance(current, (int, float)):
            raise ValueError('Unsupported parameter; not executable: ' + key)
        try:
            number = float(raw)
        except (TypeError, ValueError) as exc:
            raise ValueError(key + ' must be a finite number') from exc
        if not math.isfinite(number):
            raise ValueError(key + ' must be a finite number')
        if isinstance(current, int):
            if int(number) != number:
                raise ValueError(key + ' must be an integer')
            number = int(number)
        values[key] = number
    definition, edits = edited_definition(template, values, reason)
    if not edits:
        return project, {}
    return service.replace(project, instance_id, definition, 'Apply executable parameters (provenance-preserving)', acknowledge=True), edits


def changes_from_texts(template, texts):
    """GUI 'Apply physics parameters' parsing (gui/components.py), Qt-free: {key: editor text} -> {key: value} of the values
    that differ from the installed definition (ints stay ints; a non-integer for an int parameter is refused)."""
    current = {p.key: p.value for p in template.parameter_set.parameters}
    changes = {}
    for key, text in texts.items():
        number = float(str(text).strip())
        cur = current[key]
        if isinstance(cur, int) and not isinstance(cur, bool) and int(number) != number:
            raise ValueError(key + ' must be an integer')
        value = int(number) if isinstance(cur, int) and not isinstance(cur, bool) else number
        if value != cur:
            changes[key] = value
    return changes


def apply_parameter_texts(project, instance_id, texts, reason='Operator executable parameter edit (GUI Apply physics parameters)'):
    """(project, edits) for the GUI button: only the edited parameters become USER OVERRIDE (provenance of every other
    parameter, manufacturer and documentation kept). No change -> (project unchanged, {})."""
    from marine_sat_sim.components.catalog import assembly_for
    assembly = assembly_for(project)
    if instance_id not in assembly.instances:
        raise ValueError('Unknown installed component')
    template = assembly.definitions[assembly.instances[instance_id].definition_id]
    changes = changes_from_texts(template, texts)
    if not changes:
        return project, {}
    return apply_executable_parameters_preserving(project, instance_id, changes, reason)
