"""Explicit reference-target adapter; never substitutes for a requested real hydro."""
from datetime import datetime, timezone
from pathlib import Path
import hashlib
from marine_sat_sim.assets.registry import AssetRegistry
from marine_sat_sim.locations import resource_root
from marine_sat_sim.assets.models import AssetComposition, AssetReference
from marine_sat_sim.satellite.reference import load_nominal_geo
from marine_sat_sim.satellite.sgp4_provider import SGP4OrbitProvider, load_tle_satellite
from marine_sat_sim.satellite.moving import PropagatingObserver
from marine_sat_sim.satellite.constellation import ConstellationPayload, ConstellationTarget


EXECUTABLE_TRACKING = {'SYNTHETIC_HYDRO_GEO_REFERENCE', 'SYNTHETIC_HYDRO_SGP4_REFERENCE'}
ALLOWED_TRACKING_ROLES = {'SatelliteDefinition', 'OrbitModel', 'AntennaDefinition', 'ConstellationDefinition'}


def reference_registry():
    return AssetRegistry().discover(resource_root()/'assets')


def fingerprint(definition):
    return hashlib.sha256(definition.model_dump_json().encode()).hexdigest()


def _parse_start(value):
    if not value:
        raise ValueError('Timezone-aware simulation_start_utc required for SGP4 execution')
    epoch = datetime.fromisoformat(value)
    if epoch.tzinfo is None or epoch.utcoffset() is None:
        raise ValueError('Timezone-aware simulation_start_utc required')
    return epoch.astimezone(timezone.utc)


def _expected_fingerprints(registry, composition):
    audit = registry.validate(composition)
    if not audit['valid']:
        raise ValueError('; '.join(audit['errors']))
    resolved = [d for d in registry.definitions() if list(d.key) in audit['resolved']]
    return audit, {d.asset_id+'@'+d.version: fingerprint(d) for d in resolved}


def _assign_fingerprints(registry, composition):
    _, expected = _expected_fingerprints(registry, composition)
    composition.asset_fingerprints = expected


def _check_fingerprints(registry, composition):
    _, expected = _expected_fingerprints(registry, composition)
    if composition.asset_fingerprints != expected:
        raise ValueError('Asset snapshot fingerprint mismatch')
    if 'AntennaDefinition' in composition.assets:
        from marine_sat_sim.antenna.definition import load_antenna_reference
        load_antenna_reference(registry, composition.assets['AntennaDefinition'])


def _observer_from_tle(registry, satellite_ref, orbit_ref, start_utc):
    payload = load_tle_satellite(registry, satellite_ref)
    if payload.orbit != orbit_ref:
        raise ValueError('Selected orbit differs from satellite orbit')
    provider = SGP4OrbitProvider.from_tle(payload.tle(), payload.orbit)
    return PropagatingObserver(provider, start_utc), payload


def load_constellation_payload(registry, constellation_reference):
    descriptor = registry.resolve(constellation_reference)
    if descriptor.kind != 'ConstellationDefinition':
        raise ValueError('ConstellationDefinition required')
    payloads = [p for p in descriptor.payloads if p.format == 'marinesat.constellation.v1']
    if len(payloads) != 1:
        raise ValueError('Exactly one constellation payload required')
    result = ConstellationPayload.model_validate_json(
        registry.read_payload(constellation_reference, payloads[0].path))
    if result.constellation.key != descriptor.key:
        raise ValueError('Constellation payload identity disagrees with descriptor')
    return result


def resolve_tracking(composition):
    if composition.execution_mode not in EXECUTABLE_TRACKING:
        raise ValueError('Modular asset execution NOT_IMPLEMENTED_PHASE_1; no synthetic substitution')
    roles = set(composition.assets)
    if roles - ALLOWED_TRACKING_ROLES:
        raise ValueError('Reference tracking requires satellite/orbit; real hydrodynamic adapters are not enabled')
    has_sat = {'SatelliteDefinition', 'OrbitModel'} <= roles
    has_const = {'ConstellationDefinition', 'OrbitModel'} <= roles
    registry = reference_registry()
    _check_fingerprints(registry, composition)
    if composition.execution_mode == 'SYNTHETIC_HYDRO_GEO_REFERENCE':
        if not has_sat or has_const:
            raise ValueError('Reference tracking requires satellite/orbit; real hydrodynamic adapters are not enabled')
        satellite = load_nominal_geo(registry, composition.assets['SatelliteDefinition'])
        if satellite.orbit != composition.assets['OrbitModel']:
            raise ValueError('Selected orbit differs from satellite orbit')
        return satellite
    start = _parse_start(composition.simulation_start_utc)
    if has_sat and not has_const:
        observer, _ = _observer_from_tle(
            registry, composition.assets['SatelliteDefinition'], composition.assets['OrbitModel'], start)
        return observer
    if has_const and not has_sat:
        payload = load_constellation_payload(registry, composition.assets['ConstellationDefinition'])
        observers = {}
        for member in payload.members:
            observer, _ = _observer_from_tle(
                registry, member.satellite, composition.assets['OrbitModel'], start)
            observers[member.satellite.asset_id] = observer
        return ConstellationTarget(observers, payload.elevation_mask_rad)
    raise ValueError('SGP4 tracking requires a satellite or a constellation together with an OrbitModel')


def tracking_composition(satellite_id='satellite.turksat-5b', version='1.0.0'):
    registry = reference_registry()
    ref = AssetReference(asset_id=satellite_id, version=version, kind='SatelliteDefinition')
    satellite = load_nominal_geo(registry, ref)
    composition = AssetComposition(assets={'SatelliteDefinition': ref, 'OrbitModel': satellite.orbit},
        execution_mode='SYNTHETIC_HYDRO_GEO_REFERENCE')
    _assign_fingerprints(registry, composition)
    resolve_tracking(composition)
    return composition


def sgp4_composition(satellite_id='satellite.iridium-105', version='1.0.0', simulation_start_utc=None):
    registry = reference_registry()
    ref = AssetReference(asset_id=satellite_id, version=version, kind='SatelliteDefinition')
    payload = load_tle_satellite(registry, ref)
    start = simulation_start_utc or payload.default_simulation_start_utc.astimezone(timezone.utc).isoformat()
    composition = AssetComposition(assets={'SatelliteDefinition': ref, 'OrbitModel': payload.orbit},
        execution_mode='SYNTHETIC_HYDRO_SGP4_REFERENCE', simulation_start_utc=start)
    _assign_fingerprints(registry, composition)
    resolve_tracking(composition)
    return composition


def constellation_composition(constellation_id='constellation.iridium-next-handover-fixture',
                              version='1.0.0', simulation_start_utc=None):
    registry = reference_registry()
    ref = AssetReference(asset_id=constellation_id, version=version, kind='ConstellationDefinition')
    payload = load_constellation_payload(registry, ref)
    if payload.default_simulation_start_utc is None and simulation_start_utc is None:
        raise ValueError('Constellation simulation start is not recorded')
    start = simulation_start_utc or payload.default_simulation_start_utc.astimezone(timezone.utc).isoformat()
    member = load_tle_satellite(registry, payload.members[0].satellite)
    composition = AssetComposition(assets={'ConstellationDefinition': ref, 'OrbitModel': member.orbit},
        execution_mode='SYNTHETIC_HYDRO_SGP4_REFERENCE', simulation_start_utc=start)
    _assign_fingerprints(registry, composition)
    resolve_tracking(composition)
    return composition


def satellite_composition_for(asset_id, version='1.0.0'):
    registry = reference_registry()
    ref = AssetReference(asset_id=asset_id, version=version, kind='SatelliteDefinition')
    formats = {p.format for p in registry.resolve(ref).payloads}
    if 'marinesat.tle.v1' in formats:
        return sgp4_composition(asset_id, version)
    return tracking_composition(asset_id, version)


ROLE_LABELS = {
    'VesselDefinition': 'Vessel', 'HydrodynamicModel': 'Hydrodynamic Model', 'OceanEnvironment': 'Environment',
    'AntennaDefinition': 'Antenna Reference', 'AntennaDynamics': 'Antenna Dynamic Model',
    'ControllerDefinition': 'Controller', 'SatelliteDefinition': 'Satellite',
    'ConstellationDefinition': 'Constellation', 'OrbitModel': 'Orbit Model', 'SatelliteRFService': 'RF Service',
}

REFERENCE_ONLY_OPTIONS = {
    'HydrodynamicModel': 's175.mss published model — REFERENCE_ONLY / SOURCE_REPRODUCTION / PATH C; not executable',
}


def classify_role(kind, project):
    c = project.asset_composition
    if kind == 'HydrodynamicModel':
        return 'EXECUTABLE / SYNTHETIC'
    if kind == 'AntennaDynamics':
        return 'EXECUTABLE / SYNTHETIC'
    if kind == 'SatelliteDefinition':
        if c and c.execution_mode == 'SYNTHETIC_HYDRO_GEO_REFERENCE' and 'SatelliteDefinition' in c.assets:
            return 'REFERENCE_ONLY / OPERATOR_DATA nominal slot'
        if c and c.execution_mode == 'SYNTHETIC_HYDRO_SGP4_REFERENCE' and 'SatelliteDefinition' in c.assets:
            return 'EXECUTABLE / SGP4 public TLE; TEME not GCRF'
        return 'SYNTHETIC'
    if kind == 'OrbitModel':
        if c and c.execution_mode == 'SYNTHETIC_HYDRO_SGP4_REFERENCE':
            return 'EXECUTABLE / sgp4==2.25 TEME → PEF (polar motion NOT_MODELED)'
        return 'REFERENCE_ONLY / NOMINAL_GEO_NOT_EPHEMERIS'
    if kind == 'ConstellationDefinition':
        if c and 'ConstellationDefinition' in c.assets and c.execution_mode == 'SYNTHETIC_HYDRO_SGP4_REFERENCE':
            return 'EXECUTABLE / KEEP_WHILE_VISIBLE_ELSE_HIGHEST; ENGINEERING_SIMULATION_NOT_SERVICE_AVAILABILITY'
        return 'UNKNOWN / no verified public member ephemerides'
    if kind == 'SatelliteRFService':
        return 'UNKNOWN / pointing loss UNKNOWN without pattern'
    return 'SYNTHETIC'


def composition_summary(project):
    result = {
        'Tracking Mode': 'Legacy GEO point / DESCRIPTOR_ONLY',
        'Visual Vessel': 'procedural 17 m research loft until a licensed mesh is loaded; NOT S175; != Physical Vessel; != Hydrodynamic Model',
        'Physical Vessel': 'SYNTHETIC oscillator fixture; not a hull ['+classify_role('VesselDefinition', project)+']',
        'Hydrodynamic Model': 'SYNTHETIC exponential oscillators ['+classify_role('HydrodynamicModel', project)+']',
        'Visual Ocean': 'PARAMETER_LINKED Hs/Tp/direction; illustrative mesh; vertex equality NOT CLAIMED',
        'Physical Ocean': 'Hs/Tp/direction from experiment environment [JONSWAP SYNTHETIC]',
        'Antenna Visual': 'GENERIC_MARITIME_VISUAL / NOT OEM; AntennaVisualAsset != AntennaDynamics != AntennaRFModel',
        'Antenna Dynamic Model': 'SYNTHETIC executable coupled generic plant ['+classify_role('AntennaDynamics', project)+']',
        'Orbit provider': 'none',
        'Orbit Model': 'Nominal GEO approximation; NOT EPHEMERIS ['+classify_role('OrbitModel', project)+']',
        'Vessel': 'SYNTHETIC oscillator fixture; not a hull ['+classify_role('VesselDefinition', project)+']',
        'Environment': 'JONSWAP / explicit project seed [SYNTHETIC]',
        'Sensor Package': 'SYNTHETIC installed sensors',
        'Antenna Reference': 'None [UNKNOWN]',
        'Controller': 'Existing AZ/EL PID [SYNTHETIC]',
        'Satellite': 'Legacy configurable GEO point ['+classify_role('SatelliteDefinition', project)+']',
        'Constellation': 'None [UNKNOWN]',
        'Orbit epoch': 'not applicable',
        'Active target': 'none',
        'Visibility': 'evaluated at run time',
        'RF Service': 'UNKNOWN / not selected; POINTING_LOSS=UNKNOWN',
        'Synchronization': 'PARAMETER_LINKED',
        'Role status legend': 'EXECUTABLE / REFERENCE_ONLY / UNKNOWN — see each role line',
        'Visual Assets': ('PRODUCTION_CANDIDATE procedural research hull + maritime antenna + PARAMETER_LINKED ocean; '
                          'placeholders retained as VISUAL_FALLBACK; VesselVisualAsset != VesselDefinition != HydrodynamicModel; '
                          'AntennaVisualAsset != AntennaDynamics != AntennaRFModel; NOT S175; gates S/T DEFERRED'),
        'S175 Hydrodynamics': 'REFERENCE_ONLY / SOURCE_REPRODUCTION / PATH C / time_domain_enabled=false',
        'Validation Status': 'LEVEL 0 regression only; experimental validation NOT ESTABLISHED'}
    c = project.asset_composition
    if c and c.assets:
        result['Tracking Mode'] = c.execution_mode
        for role, label in [('SatelliteDefinition', 'Satellite'), ('OrbitModel', 'Orbit Model'),
                           ('AntennaDefinition', 'Antenna Reference'), ('ConstellationDefinition', 'Constellation'),
                           ('SatelliteRFService', 'RF Service')]:
            if role in c.assets:
                result[label] = c.assets[role].asset_id+' @ '+c.assets[role].version+' ['+classify_role(role, project)+']'
        if c.execution_mode == 'SYNTHETIC_HYDRO_GEO_REFERENCE':
            result['Orbit provider'] = 'Nominal GEO slot; NOT SGP4 / NOT ephemeris'
            result['Active target'] = c.assets.get('SatelliteDefinition').asset_id if 'SatelliteDefinition' in c.assets else 'none'
        if c.execution_mode == 'SYNTHETIC_HYDRO_SGP4_REFERENCE':
            result['Orbit provider'] = 'sgp4==2.25 TLE/OMM → TEME → ECEF_PEF_NO_POLAR_MOTION'
            result['Orbit epoch'] = c.simulation_start_utc or 'UNDECLARED'
            if 'ConstellationDefinition' in c.assets:
                result['Active target'] = 'constellation policy KEEP_WHILE_VISIBLE_ELSE_HIGHEST; runtime selected member'
            elif 'SatelliteDefinition' in c.assets:
                result['Active target'] = c.assets['SatelliteDefinition'].asset_id
        if 'HydrodynamicModel' in c.assets:
            result['Hydrodynamic Model'] = c.assets['HydrodynamicModel'].asset_id+' @ '+c.assets['HydrodynamicModel'].version+' [INCOMPATIBLE / REFERENCE_ONLY]'
            result['Validation Status'] = 'BLOCKED: REFERENCE_ONLY hydrodynamic assets cannot become executable physics'
        try:
            resolve_tracking(c)
            if c.execution_mode == 'SYNTHETIC_HYDRO_GEO_REFERENCE':
                result['Satellite'] += ' / OPERATOR_DATA nominal slot'
        except ValueError as error:
            result['Validation Status'] = 'BLOCKED: '+str(error)
    ocean=next((comp.parameters for comp in project.graph.components if comp.type=='ocean'),None)
    if ocean:
        heading=float(ocean.get('direction_rad',0))*180/3.141592653589793
        result['Physical Ocean']=(f'Hs {ocean.get("hs_m")} m / Tp {ocean.get("tp_s")} s / heading {heading:.1f} deg '
                                 '[JONSWAP linear components / vessel solution]')
        result['Visual Ocean']=(f'Hs {ocean.get("hs_m")} m / Tp {ocean.get("tp_s")} s / heading {heading:.1f} deg '
                               '[illustrative mesh + foam/wake; NOT vertex-equal]')
        result['Synchronization']='PARAMETER_LINKED'
    from marine_sat_sim.application.visual_catalog import production_visuals
    visuals=production_visuals()
    result['Visual Vessel']=visuals['vessel'].attribution
    result['Physical Vessel']=result['Vessel']
    result['Antenna Visual']=visuals['antenna'].attribution
    result['Visual Assets']=(visuals['vessel'].visual_asset_id+' + '+visuals['antenna'].visual_asset_id+
        ' + PARAMETER_LINKED ocean; placeholders retained as VISUAL_FALLBACK; '
        'VesselVisualAsset != VesselDefinition != HydrodynamicModel; '
        'AntennaVisualAsset != AntennaDynamics != AntennaRFModel; NOT S175; gates S/T DEFERRED')
    return result


def apply_composition_choice(project, kind, selection):
    """Refuse REFERENCE_ONLY physics. GEO and verified SGP4 assets remain selectable."""
    if not selection:
        return composition_summary(project)
    if selection.startswith('REFERENCE_ONLY:') or kind == 'HydrodynamicModel':
        raise ValueError('REFERENCE_ONLY assets cannot become executable physics')
    if kind == 'SatelliteDefinition' and '@' in selection:
        asset_id, version = selection.split('@', 1)
        project.asset_composition = satellite_composition_for(asset_id, version)
        target = resolve_tracking(project.asset_composition)
        if hasattr(target, 'longitude_deg'):
            next(c for c in project.graph.components if c.type == 'satellite').parameters['longitude_deg'] = target.longitude_deg
    if kind == 'ConstellationDefinition' and '@' in selection:
        asset_id, version = selection.split('@', 1)
        project.asset_composition = constellation_composition(asset_id, version)
    return composition_summary(project)
