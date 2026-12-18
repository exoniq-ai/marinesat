"""Optional schema-1 presentation extension; never changes scientific state."""
from marine_sat_sim.application.render_scene_state import to_bridge_message
from marine_sat_sim.application.vessel_visual_selection import project_render_state
from marine_sat_sim.visualization.solar_time import earth_sun
from marine_sat_sim.visualization.component_identity import IDENTITIES,generic_variant


def visual_bindings(config):
    return {role:dict(component_id=IDENTITIES[role],definition_id=d.id,component_version=d.version,visual_asset_id=d.visual_asset_id,
                     generic=generic_variant(d.id,d.visual_asset_id),
                     template=d.visual.template,color=d.visual.color,
                     status='GENERIC_VISUAL' if d.visual_asset_id is None else 'NO_SPECIFIC_VISUAL',
                     classification='VISUAL_ONLY',geometry_matched=False)
            for role,d in config.components.items()}


def bridge_message(config,row,sequence=0):
    message=to_bridge_message(project_render_state(config.project,row),sequence=sequence)
    message['earth_presentation']=earth_sun(config.epoch_utc,row['time_s'])
    message['component_visual_bindings']=visual_bindings(config)
    return message
