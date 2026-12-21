"""Display-only visual asset catalog. Never a hydrodynamic or antenna-plant source."""
import json
from pathlib import Path
from marine_sat_sim.assets.models import VisualAssetMetadata
from marine_sat_sim.locations import resource_root
from marine_sat_sim.application.visual_geometry import (
    resolved_sky_path, acquired_vessel_npz, acquired_dish_npz, production_hull, production_dish)

# Visual Vessel / Antenna Visual replacement points: a licensed mesh may replace
# these catalog entries without changing VesselDefinition, HydrodynamicModel,
# AntennaDynamics, Controller, or AntennaRFModel.

GUI_ASSETS=Path(__file__).resolve().parents[1]/'gui'/'assets'/'components'
RECEIPT=resource_root()/'assets'/'visual-acquired'/'derived'/'conversion_receipt.json'


def conversion_receipt():
    if not RECEIPT.is_file():
        return {}
    return json.loads(RECEIPT.read_text(encoding='utf-8'))


def production_visuals():
    """Production-candidate visuals. Not S175. Not OEM CAD."""
    receipt=conversion_receipt()
    hull=production_hull()
    dish=production_dish()
    sky=resolved_sky_path()
    derived=receipt.get('derived',{})
    originals=receipt.get('originals',{})
    carola_note=(' CC0 SY Carola scan retained on disk but PRODUCTION_ASSET_BLOCKED for geometry '
                 '(sparse photogrammetry soup after native inspection).' if hull.get('archived_cc0') else '')
    vessel=VisualAssetMetadata(
        visual_asset_id='visual.vessel.generic-research-v3', version='3.0.0',
        source='marine_sat_sim.application.visual_geometry.hull_mesh_v3',
        creator='MarineSat project-original GENERIC_RESEARCH_VESSEL_VISUAL_V3',
        license='Project-original / not a third-party mesh',
        attribution=('GENERIC_RESEARCH_VESSEL_VISUAL_V3. Project-original 17 m research/workboat visual. '
                     'Chine hull, not a simple loft. NOT S175. VesselVisualAsset != VesselDefinition. '
                     'hull_mesh() remains PROCEDURAL_FALLBACK.'
                     + carola_note),
        scale=1., coordinate_frame='render X-forward Y-up Z-starboard metres',
        origin_m=(0.,0.,0.), mount='illustrated waterline at Y=0; physics heave unmodified',
        lod='LOW/MEDIUM/HIGH superstructure shared; hull static',
        materials=['topsides marine cream','wet belt','antifouling underwater','boot stripe',
                   'rubbing strake','deck non-slip','superstructure','windows','metal rails','antenna platform'],
        textures=[], status='VISUAL_ONLY', gates_s_t='DEFERRED')
    antenna=VisualAssetMetadata(
        visual_asset_id='visual.antenna.generic-maritime-stabilized-v2', version='2.0.0',
        source='marine_sat_sim.application.visual_antenna',
        creator='MarineSat original GENERIC_MARITIME_STABILIZED_DISH_VISUAL_V2',
        license='Project-original / NOT OEM CAD',
        attribution=('GENERIC_MARITIME_STABILIZED_DISH_VISUAL_V2. Project-original modular AZ/EL plant. '
                     'Quality/proportions from user maritime VSAT photographs. Compact housing, horizontal-fin electronics, '
                     'cable harness. NOT OEM. NOT SeaTel/Intellian/Orbit/Cobham. '
                     'AntennaVisualAsset != AntennaDynamics. Closed radome conceals the plant; engineering mode hides the radome.'),
        scale=1., coordinate_frame='vessel → foundation → azimuth → elevation → reflector',
        origin_m=(0.,0.,-5.), mount='physics mount [0,0,-5] NED; circular deck contacts cabin roof',
        materials=['parabolic reflector','painted pedestal','drive housings','electronics','cables','opaque radome'],
        textures=[], status='VISUAL_ONLY', gates_s_t='DEFERRED')
    sky_acquired=sky.name=='kloofendal_43d_clear_puresky.png' and sky.is_file()
    return {
        'vessel': vessel,
        'ocean': VisualAssetMetadata(
            visual_asset_id='visual.ocean.parameter-linked-jonswap', version='1.0.0',
            source='marine_sat_sim.application.visual_geometry.OceanSurface',
            creator='MarineSat original',
            license='Project-original',
            attribution='Illustrative mesh samples recorded linear components. PARAMETER_LINKED Hs/Tp/direction. Seeded visual-only far-field breakup after sample(). Not vertex-equal to hydro.',
            scale=1., coordinate_frame='render X-forward Y-up Z-starboard metres',
            lod='LOW 65 / MEDIUM 129 / HIGH 193 inner samples',
            materials=['vertex-tinted water','tiled normal map','visual foam/wake'],
            textures=['procedural water normal RGBA8'], status='VISUAL_ONLY', gates_s_t='DEFERRED'),
        'antenna': antenna,
        'sky': VisualAssetMetadata(
            visual_asset_id='visual.environment.day-clear-sky', version='1.1.0' if sky_acquired else '1.0.0',
            source=str(sky) if sky.is_file() else 'Qt ProceduralSkyTextureData fallback',
            creator='Poly Haven' if sky_acquired else 'MarineSat original AI-generated equirectangular (in-project) or Qt procedural fallback',
            license='CC0 1.0' if sky_acquired else 'Project-original environment probe; Qt procedural fallback is a framework feature',
            attribution='DAY/CLEAR lighting probe only. Poly Haven kloofendal_43d_clear_puresky CC0.' if sky_acquired else 'DAY/CLEAR lighting probe only. See gui/assets/components/sky_prompt.json.',
            checksum_sha256=derived.get('sky_png',{}).get('sha256') if sky_acquired else None,
            scale=1., coordinate_frame='equirectangular skybox',
            textures=[sky.name] if sky.is_file() else [],
            status='VISUAL_ONLY', gates_s_t='DEFERRED'),
    }


def sky_path():
    return resolved_sky_path()


def visual_fallback_active():
    """True when no DAY/CLEAR sky probe file is present."""
    return not resolved_sky_path().is_file()


# Unreal visualization-client catalog. Independent of production_visuals()['vessel']
# (Qt production remains visual.vessel.generic-research-v3 / hull_mesh_v3).
# Selecting a visual here must never change VesselDefinition or HydrodynamicModel.
UNREAL_VESSEL_VISUAL_V1 = 'GENERIC_RESEARCH_VESSEL_UNREAL_VISUAL_V1'
UNREAL_VESSEL_VISUAL_V2 = 'GENERIC_RESEARCH_VESSEL_UNREAL_VISUAL_V2'
UNREAL_VESSEL_VISUAL_V3 = 'GENERIC_HIGH_DETAIL_OFFSHORE_VESSEL_UNREAL_VISUAL_V3'


def unreal_vessel_visual_catalog():
    """Modular Unreal vessel visuals. VISUAL_ONLY. Not S175. Not a digital twin."""
    v1 = VisualAssetMetadata(
        visual_asset_id='visual.vessel.generic-research-unreal-v1', version='1.0.0',
        source='marine_sat_sim.application.visual_geometry.hull_mesh_v3',
        creator='MarineSat project-original',
        license='Project-original / not a third-party mesh',
        attribution=('GENERIC_RESEARCH_VESSEL_UNREAL_VISUAL_V1. Legacy procedural / hull_mesh_v3 fallback. '
                     'VISUAL_ONLY. VesselVisualAsset != VesselDefinition != HydrodynamicModel. NOT S175.'),
        scale=1., coordinate_frame='Unreal Z-up centimetres; visual root GENERIC_RESEARCH_VESSEL_UNREAL_VISUAL_V1',
        origin_m=(0., 0., 0.), mount='illustrated waterline; physics unmodified',
        lod='LOW procedural fallback',
        materials=['project-original hull materials'],
        textures=[], status='VISUAL_ONLY', gates_s_t='DEFERRED')
    v2 = VisualAssetMetadata(
        visual_asset_id='visual.vessel.generic-research-unreal-v2', version='2.0.0',
        source='https://skfb.ly/pEr86',
        creator='gogiart',
        license='CC_BY_4_0',
        attribution=('"Research Vessel II" (https://skfb.ly/pEr86) by gogiart is licensed under Creative Commons '
                     'Attribution (http://creativecommons.org/licenses/by/4.0/). '
                     'GENERIC_RESEARCH_VESSEL_UNREAL_VISUAL_V2. MEDIUM quality. VISUAL_ONLY. EXTERNAL_VISUAL_ASSET. '
                     'Not the physical/hydrodynamic vessel. NOT S175. NON_GEOMETRY_MATCHED.'),
        checksum_sha256='37c12ead686a0d3835e3e62de6b983a58759b2c35417746d6bff99b14051a6af',
        scale=1., coordinate_frame='Unreal Z-up centimetres; RESEARCH_VESSEL_VISUAL_ROOT',
        origin_m=(0., 0., 0.), mount='visual waterline on RESEARCH_VESSEL_VISUAL_ROOT; physics unmodified',
        lod='MEDIUM',
        materials=['Research Vessel II imported materials'],
        textures=['Sketchfab OBJ maps'], status='VISUAL_ONLY', gates_s_t='DEFERRED')
    v3 = VisualAssetMetadata(
        visual_asset_id='visual.vessel.generic-high-detail-offshore-unreal-v3', version='3.0.0',
        source='https://skfb.ly/pCMv8',
        creator='Mixmamo.studio: An effortless 3D collections.',
        license='CC_BY_4_0',
        attribution=('"USS Marijem Bet - Military Cargo Ship" (https://skfb.ly/pCMv8) by Mixmamo.studio: An effortless 3D collections. '
                     'is licensed under Creative Commons Attribution (http://creativecommons.org/licenses/by/4.0/). '
                     'GENERIC_HIGH_DETAIL_OFFSHORE_VESSEL_UNREAL_VISUAL_V3. HIGH_DETAIL candidate. VISUAL_ONLY. '
                     'EXTERNAL_VISUAL_ASSET. CC_BY_4_0. Source is a military cargo ship visual. MarineSat use does NOT '
                     'imply that the scientific vessel model represents this real vessel. NOT S175. '
                     'NON_GEOMETRY_MATCHED. Physical S175_REFERENCE + this visual is a legal visualization combination, '
                     'not a digital twin.'),
        checksum_sha256='4edfc7b5c686b8208af2859ef710d6ce62051ea7585deed93e9dc99c8a0baffb',
        scale=1., coordinate_frame='Unreal Z-up centimetres; MARINESAT_VESSEL_VISUAL_ROOT_V3',
        origin_m=(0., 0., 0.), mount='same authoritative MarineSat pose as other vessel visuals; physics unmodified',
        lod='HIGH_DETAIL candidate',
        materials=['Sketchfab converted PBR (100 materials)'],
        textures=['Sketchfab converted 4K package; measured mixed 64-4096'],
        status='VISUAL_ONLY', gates_s_t='DEFERRED')
    return {
        UNREAL_VESSEL_VISUAL_V1: v1,
        UNREAL_VESSEL_VISUAL_V2: v2,
        UNREAL_VESSEL_VISUAL_V3: v3,
    }


def select_unreal_vessel_visual(visual_id, physical_vessel_id=None):
    """Independent visual selection. Does not mutate or imply a VesselDefinition."""
    catalog = unreal_vessel_visual_catalog()
    if visual_id not in catalog:
        raise ValueError('Unknown Unreal vessel visual '+str(visual_id))
    chosen = catalog[visual_id]
    return {
        'visual_id': visual_id,
        'visual_asset_id': chosen.visual_asset_id,
        'physical_vessel_id': physical_vessel_id,
        'scientific_unchanged': True,
        'visual_only': True,
        'geometry_matched': False,
        'digital_twin': False,
        'status': chosen.status,
        'attribution': chosen.attribution,
    }
