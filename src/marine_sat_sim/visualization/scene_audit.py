"""Read-only scene evidence. No actor, asset or scientific state mutation."""
import json
import os
from datetime import datetime, timezone
from pathlib import Path
from uuid import uuid4


def inspect_actor(u, actor):
    row = {'name': actor.get_actor_label(), 'path': actor.get_path_name(), 'errors': {}}
    def read(key, getter):
        try:
            row[key] = getter()
        except Exception as exc:
            row[key] = None
            row['errors'][key] = str(exc)
    read('parent', lambda: None if actor.get_attach_parent_actor() is None else actor.get_attach_parent_actor().get_path_name())
    read('tags', lambda: [str(t) for t in actor.get_editor_property('tags')])
    read('world_transform', lambda: str(actor.get_actor_transform()))
    for prop in ('relative_location', 'relative_rotation', 'relative_scale3d'):
        read(prop, lambda prop=prop: str(actor.get_editor_property('root_component').get_editor_property(prop)))
    read('hidden_editor', actor.is_temporarily_hidden_in_editor)
    read('hidden_game', lambda: bool(actor.get_editor_property('hidden')))
    read('bounds_center_extent_cm', lambda: [[float(v.x), float(v.y), float(v.z)] for v in actor.get_actor_bounds(False)])
    row['components'] = []
    for component in actor.get_components_by_class(u.PrimitiveComponent):
        item = {'path': component.get_path_name(), 'materials': []}
        try:
            mesh = component.get_editor_property('static_mesh') if isinstance(component, u.StaticMeshComponent) else None
            item['source_asset'] = None if mesh is None else mesh.get_path_name()
            for slot in range(component.get_num_materials()):
                material = component.get_material(slot)
                path = None if material is None else material.get_path_name()
                item['materials'].append({'slot': slot, 'path': path,
                    'missing_or_default': path is None or 'WorldGridMaterial' in path or 'DefaultMaterial' in path})
        except Exception as exc:
            item['error'] = str(exc)
        row['components'].append(item)
    light = actor.get_component_by_class(u.DirectionalLightComponent)
    if light is not None:
        for prop in ('forward_shading_priority', 'intensity', 'atmosphere_sun_light', 'atmosphere_sun_light_index'):
            read('light_' + prop, lambda prop=prop: str(light.get_editor_property(prop)))
    return row


def write_scene_audit(u, stage, context=None, directory=None):
    directory = Path(directory or r'D:\MarineSat_Unreal\Logs\SceneAudit')
    directory.mkdir(parents=True, exist_ok=True)
    now = datetime.now(timezone.utc)
    report = {'utc': now.isoformat(), 'pid': os.getpid(), 'stage': stage,
              'classification': 'VISUAL_ONLY', 'context': context or {}, 'actors': []}
    for actor in u.get_editor_subsystem(u.EditorActorSubsystem).get_all_level_actors():
        try:
            report['actors'].append(inspect_actor(u, actor))
        except Exception as exc:
            report['actors'].append({'error': str(exc), 'actor': str(actor)})
    try:
        report['camera_location_rotation'] = str(u.get_editor_subsystem(u.UnrealEditorSubsystem).get_level_viewport_camera_info())
    except Exception as exc:
        report['camera_error'] = str(exc)
    path = directory / (now.strftime('%Y%m%dT%H%M%S_%f') + '_' + uuid4().hex + '.json')
    with path.open('x', encoding='utf-8') as stream:
        json.dump(report, stream, indent=2, ensure_ascii=False)
    return str(path)
