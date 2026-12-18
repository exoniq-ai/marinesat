"""Stable renderer-neutral IDs and approved generic illustrations. Not CAD."""
ROLES=('az_motor','el_motor','az_gearbox','el_gearbox','encoder','imu','current_sensor','controller','antenna')
IDENTITIES={role:'component.'+role for role in ROLES}
PART_ROLES={
    'AZ motor barrel':'az_motor','AZ motor cooling band':'az_motor',
    'EL servo motor':'el_motor','EL servo junction':'el_motor',
    'AZ gearbox':'az_gearbox','EL reduction housing':'el_gearbox','EL service cover':'el_gearbox',
    'Gear cover bolt washer':'el_gearbox','Gear cover bolt hex':'el_gearbox',
    'AZ encoder connector':'encoder',
}
VARIANTS={
    'generic.motor.higher_k':('motor-b',(1.18,1.18,1.12)),
    'generic.motor.lower_inertia':('motor-c',(.88,.88,.92)),
    'generic.gearbox.8':('gearbox-b',(1.1,.9,1.1)),
    'generic.gearbox.12':('gearbox-c',(1.18,1.1,1.12)),
}


def generic_variant(definition_id,visual_asset_id=None):
    name,scale=VARIANTS.get(definition_id,('baseline',(1.,1.,1.)))
    return dict(asset_id='visual.component.generic.'+name,scale=scale,
        status='GENERIC_VISUAL' if visual_asset_id is None else 'NO_SPECIFIC_VISUAL',
        requested_asset_id=visual_asset_id,geometry_source='Project-original illustrative housings; not parameter-derived or OEM')


def selection_event(component_id):
    if component_id not in IDENTITIES.values():raise ValueError('Unknown stable component identity')
    return dict(type='marinesat.component_selection',schema_version=1,component_id=component_id)


def selection_role(event):
    if event.get('type')!='marinesat.component_selection' or event.get('schema_version')!=1:
        raise ValueError('Invalid component selection event')
    selection_event(event.get('component_id'))
    return event['component_id'].split('.',1)[1]
