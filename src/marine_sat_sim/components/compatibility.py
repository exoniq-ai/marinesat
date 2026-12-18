"""Explicit configuration checks; UNKNOWN is never inferred as compatible."""
from .models import CompatibilityResult


def compatibility(definition,slot):
    checks={};reasons=[]
    def check(key,state,why):checks[key]=state;reasons.append(why)
    check('category','COMPATIBLE' if definition.category in slot.allowed_categories else 'INCOMPATIBLE',f'Category {definition.category}; slot permits {[c.value for c in slot.allowed_categories]}')
    for required in slot.required_interfaces:
        actual=next((i for i in definition.interfaces if i.kind==required.kind and i.name==required.name),None)
        key=required.kind+':'+required.name
        if actual is None or actual.semantics is None or required.semantics is None:check(key,'UNKNOWN',key+' interface data missing');continue
        state='COMPATIBLE' if actual.semantics==required.semantics and actual.protocol==required.protocol else 'INCOMPATIBLE'
        check(key,state,key+f' semantics/protocol: {actual.semantics} / {actual.protocol} vs {required.semantics} / {required.protocol}')
        if required.kind=='ELECTRICAL':
            if None in (slot.bus_voltage_V,actual.minimum_voltage_V,actual.maximum_voltage_V):check('voltage','UNKNOWN','Voltage range not provided')
            else:check('voltage','COMPATIBLE' if actual.minimum_voltage_V<=slot.bus_voltage_V<=actual.maximum_voltage_V else 'INCOMPATIBLE',f'Bus {slot.bus_voltage_V} V; accepted range {actual.minimum_voltage_V}–{actual.maximum_voltage_V} V')
            if None in (actual.required_current_A,slot.drive_current_A):check('current','UNKNOWN','Current requirement/capability unknown')
            else:check('current','COMPATIBLE' if actual.required_current_A<=slot.drive_current_A else 'INCOMPATIBLE',f'Required {actual.required_current_A} A; drive capability {slot.drive_current_A} A')
    if slot.envelope_m is not None:
        if definition.envelope_m is None:check('envelope','UNKNOWN','Component mounting envelope not provided')
        else:check('envelope','COMPATIBLE' if all(a<=b for a,b in zip(definition.envelope_m,slot.envelope_m)) else 'INCOMPATIBLE',f'Envelope {definition.envelope_m} m; permitted {slot.envelope_m} m')
    if slot.maximum_mass_kg is not None:
        check('mass','UNKNOWN' if definition.housing_mass_kg is None else 'COMPATIBLE' if definition.housing_mass_kg<=slot.maximum_mass_kg else 'INCOMPATIBLE','Mass limit checked only when supplied')
    if definition.provenance.origin=='USER PROVIDED':check('user_data','CONDITIONALLY COMPATIBLE','User-provided inputs require explicit acknowledgement; not manufacturer verified')
    state=next((s for s in ('INCOMPATIBLE','UNKNOWN','CONDITIONALLY COMPATIBLE') if s in checks.values()),'COMPATIBLE')
    return CompatibilityResult(state=state,checks=checks,reasons=reasons)


def ranked_candidates(catalog,slot,query='',compatible_only=False):
    ranked=[]
    for d in catalog.search(query=query):
        if d.category not in slot.allowed_categories:continue
        result=compatibility(d,slot)
        if compatible_only and result.state not in ('COMPATIBLE','CONDITIONALLY COMPATIBLE'):continue
        ranked.append((d,result))
    order={'COMPATIBLE':0,'CONDITIONALLY COMPATIBLE':1,'UNKNOWN':2,'INCOMPATIBLE':3}
    return sorted(ranked,key=lambda pair:(order[pair[1].state],pair[0].name,pair[0].id))
