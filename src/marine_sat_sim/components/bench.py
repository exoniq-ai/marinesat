"""Operator-facing checks and recorded configuration differences; no new physics."""
from .compatibility import compatibility as interface_compatibility
from .models import CompatibilityResult
from .catalog import generic_catalog, assembly_for

LABELS = {'COMPATIBLE': 'COMPATIBLE', 'CONDITIONALLY COMPATIBLE': 'COMPATIBLE WITH WARNING',
          'UNKNOWN': 'INSUFFICIENT DATA', 'INCOMPATIBLE': 'INCOMPATIBLE'}


def compatibility(definition, slot):
    """Add completeness/model/limit checks to the retained interface contract."""
    from .binding import validate_definition
    result = interface_compatibility(definition, slot)
    checks = dict(result.checks); reasons = list(result.reasons)
    templates = [d for d in generic_catalog().definitions.values() if d.category == definition.category]
    required = {p.key for p in templates[0].parameter_set.parameters if p.effect == 'PHYSICS-ACTIVE'} if templates else set()
    supplied = {p.key for p in definition.parameter_set.parameters if p.value is not None and p.effect == 'PHYSICS-ACTIVE'}
    missing = required - supplied
    checks['PARAMETER COMPLETENESS'] = 'UNKNOWN' if missing else 'COMPATIBLE'
    if missing: reasons.append('Missing executable inputs: ' + ', '.join(sorted(missing)))
    model_ok = bool(templates) and definition.physics_model == templates[0].physics_model
    checks['MODEL SUPPORT'] = 'COMPATIBLE' if model_ok else 'INCOMPATIBLE'
    if not model_ok: reasons.append('No executable adapter for declared model: ' + definition.physics_model)
    try:
        validate_definition(definition)
        checks['LIMITS'] = 'COMPATIBLE'
    except ValueError as exc:
        checks['LIMITS'] = 'UNKNOWN' if missing else 'INCOMPATIBLE'
        reasons.append(str(exc))
    for layer, prefixes in [('ROLE', ('category',)), ('MECHANICAL', ('MECHANICAL:', 'envelope', 'mass')),
                             ('ELECTRICAL', ('ELECTRICAL:', 'SIGNAL:', 'voltage', 'current'))]:
        values = [state for key, state in checks.items() if key.startswith(prefixes)]
        checks[layer] = next((s for s in ('INCOMPATIBLE', 'UNKNOWN', 'CONDITIONALLY COMPATIBLE') if s in values), 'COMPATIBLE')
    state = next((s for s in ('INCOMPATIBLE', 'UNKNOWN', 'CONDITIONALLY COMPATIBLE') if s in checks.values()), 'COMPATIBLE')
    return CompatibilityResult(state=state, checks=checks, reasons=reasons)


def configuration_differences(before, after):
    """Use frozen project snapshots; never run the engine to explain a difference."""
    a, b = assembly_for(before), assembly_for(after)
    return definition_differences({k:a.definitions[i.definition_id] for k,i in a.instances.items()},
                                  {k:b.definitions[i.definition_id] for k,i in b.instances.items()})


def definition_differences(before, after):
    differences = []
    for role in sorted(before.keys() | after.keys()):
        left, right = before.get(role), after.get(role)
        if left == right: continue
        old = {p.key: p for p in left.parameter_set.parameters} if left else {}
        new = {p.key: p for p in right.parameter_set.parameters} if right else {}
        parameters = []
        for key in sorted(old.keys() | new.keys()):
            x, y = old.get(key), new.get(key)
            if x and y and (x.value, x.unit, x.effect) == (y.value, y.unit, y.effect): continue
            parameters.append(dict(parameter=key, before=x.value if x else None, after=y.value if y else None,
                unit=(y or x).unit, effect=(y or x).effect))
        differences.append(dict(role=role, before=left.name if left else None, after=right.name if right else None,
            before_id=left.id if left else None, after_id=right.id if right else None, parameters=parameters))
    return differences


def stored_configuration_differences(left, right):
    if left.get('next8_configuration') or right.get('next8_configuration'):
        if not (left.get('next8_configuration') and right.get('next8_configuration')):return None
        from marine_sat_sim.parametric.models import SimulationConfiguration
        a=SimulationConfiguration.model_validate(left['next8_configuration'])
        b=SimulationConfiguration.model_validate(right['next8_configuration'])
        return definition_differences(a.components,b.components)
    if left.get('project_snapshot') and right.get('project_snapshot'):
        from marine_sat_sim.application.project import Project
        return configuration_differences(Project.model_validate(left['project_snapshot']),Project.model_validate(right['project_snapshot']))
    return None


def difference_text(differences):
    lines = ['CONFIGURATION DIFFERENCES']
    for d in differences:
        lines += [d['role'].upper(), f"  {d['before']} → {d['after']}"]
        lines += [f"  {p['parameter']}: {p['before']} → {p['after']} {p['unit']} ({p['effect']})" for p in d['parameters']]
    return '\n'.join(lines if differences else lines + ['No component parameter/definition differences.'])
