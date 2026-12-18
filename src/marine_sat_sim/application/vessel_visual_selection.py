"""Unreal presentation selection, persisted only in the existing display dict.

No scientific model owner, solver or AssetRegistry is replaced. Old Qt visual
identities are left untouched; the separate Unreal client defaults to V1.
"""
from .visual_catalog import unreal_vessel_visual_catalog, UNREAL_VESSEL_VISUAL_V1

DISPLAY_KEY = 'unreal_visual_vessel_asset_id'


def resolve_visual(value=None):
    catalog = unreal_vessel_visual_catalog()
    for identity, asset in catalog.items():
        if value in (identity, asset.visual_asset_id):
            return asset.visual_asset_id
    return catalog[UNREAL_VESSEL_VISUAL_V1].visual_asset_id


def selected_visual(project):
    return resolve_visual(project.display.get(DISPLAY_KEY))


def set_visual(project, value):
    selected = resolve_visual(value)
    project.display[DISPLAY_KEY] = selected
    return selected


def project_render_state(project, row):
    from .render_scene_state import from_simulation_row
    overrides=dict(visual_vessel_id=selected_visual(project))
    from .antenna_visual_selection import selected_visual as antenna_visual, radome_visible
    overrides.update(visual_antenna_id=antenna_visual(project), radome_visible=radome_visible(project))
    ocean=next((c.parameters for c in project.graph.components if c.type=='ocean'),{})
    for source,target in (('hs_m','ocean_hs_m'),('tp_s','ocean_tp_s'),('direction_rad','ocean_heading_rad')):
        if source in ocean:overrides[target]=float(ocean[source])
    if project.asset_composition:
        for role,key in (('VesselDefinition','physical_vessel_id'),('HydrodynamicModel','hydrodynamic_model_id')):
            if role in project.asset_composition.assets:overrides[key]=project.asset_composition.assets[role].asset_id
    return from_simulation_row(row, **overrides)


def selection_metadata(project):
    return dict(visual_vessel_asset_id=selected_visual(project),
                classification='VISUAL_ONLY', geometry='NON_GEOMETRY_MATCHED')
