"""Transactional assembly operations and configuration snapshots."""
import csv
import json
from pathlib import Path
from .models import *
from .catalog import assembly_for,TYPE_DEFINITION
from .compatibility import compatibility


def health(assembly):
    return {key:compatibility(assembly.definitions[i.definition_id],assembly.slots[i.slot_id]) for key,i in assembly.instances.items()}


def validate_assembly(project,executable=False):
    from .binding import validate_definition
    a=assembly_for(project)
    if set(a.instances)!={c.id for c in project.graph.components if c.type in TYPE_DEFINITION}:raise ValueError('Assembly identities must match engineering graph IDs')
    for key,i in a.instances.items():
        d=a.definitions[i.definition_id];validate_definition(d)
        result=compatibility(d,a.slots[i.slot_id])
        if executable:
            if result.state=='INCOMPATIBLE':raise ValueError(key+': incompatible — '+'; '.join(result.reasons))
            if result.state in ('UNKNOWN','CONDITIONALLY COMPATIBLE') and not i.unknown_compatibility_acknowledged:raise ValueError(key+': compatibility acknowledgement required')
            if a.slots[i.slot_id].placement_support!='SUPPORTED':raise ValueError(key+': installation physics NOT YET MODELED')
            if d.category==Category.IMU and i.installation.parent_frame!='vessel_body':raise ValueError('Only vessel-body-fixed IMU installations modeled')
    return a


def replace(project,instance_id,candidate,reason='User replacement',acknowledge=False):
    from .binding import validate_definition
    validate_definition(candidate)
    updated=project.model_copy(deep=True);a=assembly_for(updated).model_copy(deep=True);i=a.instances[instance_id]
    result=compatibility(candidate,a.slots[i.slot_id])
    if result.state=='INCOMPATIBLE':raise ValueError('; '.join(result.reasons))
    if result.state!='COMPATIBLE' and not acknowledge:raise ValueError('Explicit acknowledgement required: '+result.state)
    if candidate.id in a.definitions and a.definitions[candidate.id]!=candidate:raise ValueError('Definition ID is immutable; create a new revision/ID')
    previous=i.definition_id;a.definitions[candidate.id]=candidate.model_copy(deep=True);i.definition_id=candidate.id;i.unknown_compatibility_acknowledged=acknowledge
    a.history.append(ReplacementRecord(instance_id=instance_id,previous_definition_id=previous,new_definition_id=candidate.id,reason=reason,
        previous_installation=i.installation,new_installation=i.installation,previous_slot_id=i.slot_id,new_slot_id=i.slot_id,compatibility=result))
    updated.engineering=AssemblyConfiguration.model_validate(a.model_dump());updated.validate_project(True);return updated


def relocate(project,instance_id,slot_id,orientation=(0.,0.,0.)):
    import math
    if any(abs(v)>math.pi/3 for v in orientation):raise ValueError('Initial IMU orientation support: each angle within ±60 degrees')
    updated=project.model_copy(deep=True);a=assembly_for(updated).model_copy(deep=True);i=a.instances[instance_id];slot=a.slots[slot_id]
    if a.definitions[i.definition_id].category!=Category.IMU:raise ValueError('Placement editor currently supports IMU only')
    if slot.placement_support!='SUPPORTED':raise ValueError('Placement physics NOT YET MODELED')
    result=compatibility(a.definitions[i.definition_id],slot)
    if result.state=='INCOMPATIBLE':raise ValueError('; '.join(result.reasons))
    transform=slot.transform.model_copy(update={'orientation_rpy_rad':tuple(orientation)})
    a.history.append(ReplacementRecord(instance_id=instance_id,previous_definition_id=i.definition_id,new_definition_id=i.definition_id,reason='Sensor installation change',
        previous_installation=i.installation,new_installation=transform,previous_slot_id=i.slot_id,new_slot_id=slot_id,compatibility=result))
    i.slot_id=slot_id;i.installation=transform;i.parent_instance_id=slot.parent_instance_id
    updated.engineering=AssemblyConfiguration.model_validate(a.model_dump());updated.validate_project(True);return updated


def undo(project):
    a=assembly_for(project)
    if not a.history:raise ValueError('No replacement/installation history')
    event=a.history[-1];updated=project.model_copy(deep=True);updated.engineering=a.model_copy(deep=True)
    i=updated.engineering.instances[event.instance_id];current_definition=i.definition_id;current_installation=i.installation;current_slot=i.slot_id
    i.definition_id=event.previous_definition_id;i.installation=event.previous_installation;i.slot_id=event.previous_slot_id
    i.parent_instance_id=updated.engineering.slots[i.slot_id].parent_instance_id;i.unknown_compatibility_acknowledged=True
    updated.engineering.history.append(ReplacementRecord(instance_id=i.id,previous_definition_id=current_definition,new_definition_id=i.definition_id,reason='Reversal of '+event.id,
        previous_installation=current_installation,new_installation=i.installation,previous_slot_id=current_slot,new_slot_id=i.slot_id,
        compatibility=compatibility(updated.engineering.definitions[i.definition_id],updated.engineering.slots[i.slot_id])))
    updated.validate_project(True);return updated


def custom_definition(template,name,values,notes):
    from .binding import validate_definition
    d=template.model_copy(deep=True);d.id='user.'+identity();d.name='USER-DEFINED — '+name;d.manufacturer=None;d.model_number=None;d.part_number=None
    d.description=notes;d.provenance=Provenance(origin='USER PROVIDED',source=notes or 'User-provided synthetic engineering inputs')
    d.parameter_set.id=d.id+'.parameters';d.documentation=[]
    unknown=set(values)-{p.key for p in d.parameter_set.parameters}
    if unknown:raise ValueError('Unknown custom parameter keys: '+str(unknown))
    for p in d.parameter_set.parameters:
        if p.key in values:p.value=values[p.key]
        p.provenance=d.provenance.model_copy(deep=True)
    if d.category==Category.MOTOR:
        v=d.parameter_set.values()
        for i in d.interfaces:
            if i.kind=='ELECTRICAL':i.maximum_voltage_V=float(v['voltage_limit']);i.required_current_A=float(v['current_limit'])
    d=ComponentDefinition.model_validate(d.model_dump());validate_definition(d);return d


def apply_executable_parameters(project, instance_id, changes):
    """Install a physics-active edit through the existing catalog replacement.

    VISUAL-ONLY, METADATA-ONLY, and unknown keys are refused. The returned
    project is what the next compile binds. The caller's project is unchanged
    when the edit is refused.
    """
    import math
    if not isinstance(changes, dict) or not changes:
        raise ValueError('No executable parameter change')
    assembly = assembly_for(project)
    if instance_id not in assembly.instances:
        raise ValueError('Unknown installed component')
    template = assembly.definitions[assembly.instances[instance_id].definition_id]
    by_key = {parameter.key: parameter for parameter in template.parameter_set.parameters}
    unknown = sorted(key for key in changes if key not in by_key)
    if unknown:
        raise ValueError('Unsupported parameter; not executable: ' + ', '.join(unknown))
    inactive = sorted(key for key in changes if by_key[key].effect != 'PHYSICS-ACTIVE')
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
    if all(values[key] == by_key[key].value for key in values):
        return project
    definition = custom_definition(template, template.name, values, 'Operator executable parameter edit')
    return replace(project, instance_id, definition, 'Apply executable parameters', acknowledge=True)


def snapshot(project):
    a=assembly_for(project)
    return dict(schema_version=1,assembly=a.model_dump(mode='json'),health={k:v.model_dump() for k,v in health(a).items()},
        scientific_status='SYNTHETIC HYDRODYNAMIC VERIFICATION ONLY / PHYSICAL VALIDATION PENDING',visual_fidelity='OPEN')


def export_configuration(project,folder):
    folder=Path(folder);folder.mkdir(parents=True,exist_ok=False)
    (folder/'configuration.json').write_text(json.dumps(snapshot(project),indent=2),encoding='utf-8')
    a=assembly_for(project)
    with (folder/'component_list.csv').open('w',encoding='utf-8',newline='') as f:
        writer=csv.DictWriter(f,fieldnames=['instance_id','parent','category','manufacturer','model','definition_id','parameter_set_id','revision','slot','installation','provenance','validation'])
        writer.writeheader()
        for i in a.instances.values():
            d=a.definitions[i.definition_id];writer.writerow(dict(instance_id=i.id,parent=i.parent_instance_id,category=d.category,manufacturer=d.manufacturer or 'UNKNOWN / NOT PROVIDED',
                model=d.name,definition_id=d.id,parameter_set_id=d.parameter_set.id,revision=d.parameter_set.revision,slot=i.slot_id,installation=i.installation.model_dump_json(),provenance=d.provenance.origin,validation=d.provenance.physical_validation))
