"""Unreal client for satellite, Earth, and LOS presentation. Not an orbit solver."""
import math

from .earth_visual import (
    ASSET_TEXTURE, ATMOSPHERE_MATERIAL, EARTH_MATERIAL, NIGHT_FLOOR, PRESENTATION_SUN, SOURCE_FILE,
)
from .satellite_fill import FILL_AFFECTS
from .satellite_geometry import (
    build_geo, build_leo, build_marker, circle_points, earth_sphere, ribbon, star_field,
)
from .satellite_runtime import (
    EARTH_RADIUS_RENDER_CM, FOCUS_MODE, GEO_ID, LOCAL_MODE, OVERVIEW_MODE, SKY_RADIUS_CM,
    presentation_cm, renderer_cm_from_metres, resolve, resolve_mode, sky_offset_cm,
    pointing_error_label, visibility_label,
)

ASSET = '/Game/MarineSat/SatelliteV1'
# EARTH_POLISH_20260923D is retired. Presentation Earth is the NASA texture.
EARTH_LIT = """
// EARTH_READABILITY_20260924 VISUAL_ONLY Blue Marble. Night floor is presentation lighting.
float3 n = normalize(Normal);
float3 sunDir = normalize(float3(%s, %s, %s));
float ndl = dot(n, sunDir);
float term = smoothstep(-0.06, 0.40, ndl);
float shade = %s + (1.0 - %s) * term;
float3 color = Albedo.rgb * shade;
float wet = saturate((Albedo.b - max(Albedo.r, Albedo.g)) * 4.0);
float3 viewDir = normalize(View);
float spec = pow(saturate(dot(n, normalize(sunDir + viewDir))), 48.0) * wet * term;
return color + spec * float3(0.10, 0.12, 0.14);
""" % (*PRESENTATION_SUN, NIGHT_FLOOR, NIGHT_FLOOR)
EARTH_ROUGH = """
float wet = saturate((Albedo.b - max(Albedo.r, Albedo.g)) * 5.0);
return lerp(0.82, 0.18, wet);
"""
ATMOSPHERE_CODE = """
// ATMOSPHERE_LIMB_20260924 additive Fresnel. Stronger on the sunlit edge.
float3 n = normalize(Normal);
float3 v = normalize(View);
float3 sunDir = normalize(float3(%s, %s, %s));
float fres = pow(saturate(1.0 - abs(dot(n, v))), 3.6);
float lit = saturate(dot(n, sunDir));
float gain = 0.16 + 0.84 * lit;
return float3(0.20, 0.46, 0.78) * fres * gain * 0.42;
""" % PRESENTATION_SUN
COLORS = {
    'MLI': ((0.74, 0.56, 0.24), 0.62, 0.40),
    'Solar': ((0.06, 0.14, 0.32), 0.42, 0.34),
    'Radiator': ((0.84, 0.86, 0.88), 0.18, 0.48),
    'Structure': ((0.64, 0.66, 0.70), 0.78, 0.34),
    'Antenna': ((0.80, 0.82, 0.84), 0.36, 0.42),
    'Marker': ((0.75, 0.62, 0.28), 0.2, 0.45),
    'Required': ((0.93, 0.91, 0.84), 0.0, 0.55),
    'Boresight': ((0.62, 0.36, 0.16), 0.0, 0.5),
    'Orbit': ((0.78, 0.84, 0.88), 0.0, 0.35),
    'Belt': ((0.28, 0.32, 0.34), 0.0, 0.7),
}


class UnrealSatelliteBackend:
    def __init__(self, unreal):
        self.u = unreal
        self.built = False
        self.actors = {}
        self.members = []
        self.texts = {}
        self.fill_light = None
        self.fill_isolated = False

    def prepare(self):
        if self.built:
            return
        u = self.u
        self.sub = u.get_editor_subsystem(u.EditorActorSubsystem)
        for actor in list(self.sub.get_all_level_actors()):
            if actor.get_actor_label().startswith('SAT_'):
                self.sub.destroy_actor(actor)
        self.materials = self._materials()
        self.actors['EARTH'] = self._mesh('SAT_EARTH', earth_sphere(EARTH_RADIUS_RENDER_CM, 48), 'Earth')
        self.actors['ATMOSPHERE'] = self._mesh(
            'SAT_ATMOSPHERE', earth_sphere(EARTH_RADIUS_RENDER_CM * 1.025, 32), 'Atmosphere')
        self.actors['GEO'] = self._assembly('SAT_GEO', build_geo())
        self.actors['LEO'] = self._assembly('SAT_LEO', build_leo())
        self.actors['MARKER'] = self._assembly('SAT_MARKER', build_marker())
        belt_radius = renderer_cm_from_metres((42164000.0, 0.0, 0.0))[0]
        self.actors['BELT'] = self._mesh('SAT_GEO_BELT', ribbon(circle_points(belt_radius, 128), 350.0), 'Belt')
        self.actors['EQUATOR'] = self._mesh(
            'SAT_EQUATOR', ribbon(circle_points(EARTH_RADIUS_RENDER_CM * 1.02, 96), 180.0), 'Belt')
        self.actors['STARS'] = self._mesh('SAT_STARS', star_field(), 'Required')
        self.actors['REQUIRED'] = None
        self.actors['BORESIGHT'] = None
        self.actors['ORBIT'] = None
        self.actors['OVERVIEW_LOS'] = None
        for name in ('STATUS', 'ERROR'):
            actor = self.sub.spawn_actor_from_class(u.TextRenderActor, u.Vector(0, 0, 0))
            actor.set_actor_label('SAT_TEXT_' + name)
            component = actor.get_component_by_class(u.TextRenderComponent)
            try:
                component.set_editor_property('text_render_color', u.Color(232, 226, 210, 255))
            except Exception:
                pass
            self.texts[name] = actor
        self._create_fill_light()
        self.built = True
        self._hide_all()

    def _import_earth_texture(self, unreal_module, tools):
        texture = unreal_module.load_asset(ASSET_TEXTURE)
        if texture is not None:
            return texture
        task = unreal_module.AssetImportTask()
        task.filename = SOURCE_FILE
        task.destination_path = '/Game/MarineSat/Earth'
        task.destination_name = 'T_BlueMarbleNG_200412'
        task.automated = True
        task.replace_existing = False
        task.save = True
        tools.import_asset_tasks([task])
        texture = unreal_module.load_asset(ASSET_TEXTURE)
        if texture is None:
            raise RuntimeError('Blue Marble texture was not imported')
        try:
            texture.set_editor_property('srgb', True)
            unreal_module.EditorAssetLibrary.save_loaded_asset(texture)
        except Exception:
            pass
        return texture

    def _custom(self, unreal_module, library, material, code, output, x, y, inputs):
        node = library.create_material_expression(material, unreal_module.MaterialExpressionCustom, x, y)
        node.set_editor_property('code', code)
        node.set_editor_property('output_type', output)
        pins = []
        for name in inputs:
            item = unreal_module.CustomInput()
            item.set_editor_property('input_name', name)
            pins.append(item)
        node.set_editor_property('inputs', pins)
        return node

    def _earth_material(self, unreal_module, library, tools):
        """NASA Blue Marble, unlit, with a presentation night floor. The texture is not replaced."""
        name = EARTH_MATERIAL
        material = unreal_module.load_asset(ASSET + '/' + name)
        if material is not None:
            self._refresh_custom(unreal_module, library, material, EARTH_LIT)
            return material
        texture = self._import_earth_texture(unreal_module, tools)
        material = tools.create_asset(name, ASSET, unreal_module.Material, unreal_module.MaterialFactoryNew())
        if material is None:
            raise RuntimeError('Earth material was not created')
        material.set_editor_property('two_sided', False)
        material.set_editor_property('shading_model', unreal_module.MaterialShadingModel.MSM_UNLIT)
        sample = library.create_material_expression(material, unreal_module.MaterialExpressionTextureSample, -500, 0)
        sample.set_editor_property('texture', texture)
        uv = library.create_material_expression(material, unreal_module.MaterialExpressionTextureCoordinate, -720, 0)
        library.connect_material_expressions(uv, '', sample, 'UVs')
        normal = library.create_material_expression(material, unreal_module.MaterialExpressionVertexNormalWS, -720, 180)
        view = library.create_material_expression(material, unreal_module.MaterialExpressionCameraVectorWS, -720, 320)
        lit = self._custom(
            unreal_module, library, material, EARTH_LIT,
            unreal_module.CustomMaterialOutputType.CMOT_FLOAT3, -180, 0, ('Albedo', 'Normal', 'View'))
        library.connect_material_expressions(sample, '', lit, 'Albedo')
        library.connect_material_expressions(normal, '', lit, 'Normal')
        library.connect_material_expressions(view, '', lit, 'View')
        library.connect_material_property(lit, '', unreal_module.MaterialProperty.MP_EMISSIVE_COLOR)
        library.recompile_material(material)
        unreal_module.EditorAssetLibrary.save_loaded_asset(material)
        return material

    def _refresh_custom(self, unreal_module, library, material, code):
        changed = False
        for expr in library.get_material_expressions(material):
            if expr.get_class().get_name() != 'MaterialExpressionCustom':
                continue
            if expr.get_editor_property('code') != code:
                expr.set_editor_property('code', code)
                changed = True
        if changed:
            library.recompile_material(material)
            unreal_module.EditorAssetLibrary.save_loaded_asset(material)

    def _atmosphere_material(self, unreal_module, library, tools):
        name = ATMOSPHERE_MATERIAL
        material = unreal_module.load_asset(ASSET + '/' + name)
        if material is not None:
            self._refresh_custom(unreal_module, library, material, ATMOSPHERE_CODE)
            return material
        material = tools.create_asset(name, ASSET, unreal_module.Material, unreal_module.MaterialFactoryNew())
        if material is None:
            raise RuntimeError('Atmosphere material was not created')
        material.set_editor_property('blend_mode', unreal_module.BlendMode.BLEND_ADDITIVE)
        material.set_editor_property('shading_model', unreal_module.MaterialShadingModel.MSM_UNLIT)
        normal = library.create_material_expression(material, unreal_module.MaterialExpressionVertexNormalWS, -400, 0)
        view = library.create_material_expression(material, unreal_module.MaterialExpressionCameraVectorWS, -400, 120)
        glow = self._custom(
            unreal_module, library, material, ATMOSPHERE_CODE,
            unreal_module.CustomMaterialOutputType.CMOT_FLOAT3, -80, 40, ('Normal', 'View'))
        library.connect_material_expressions(normal, '', glow, 'Normal')
        library.connect_material_expressions(view, '', glow, 'View')
        library.connect_material_property(glow, '', unreal_module.MaterialProperty.MP_EMISSIVE_COLOR)
        library.recompile_material(material)
        unreal_module.EditorAssetLibrary.save_loaded_asset(material)
        return material

    def _materials(self):
        u = self.u
        mel = u.MaterialEditingLibrary
        tools = u.AssetToolsHelpers.get_asset_tools()
        found = {}
        found['Earth'] = self._earth_material(u, mel, tools)
        found['Atmosphere'] = self._atmosphere_material(u, mel, tools)
        for name, (rgb, metallic, roughness) in COLORS.items():
            path = f'{ASSET}/M_{name}_20260924P'
            material = u.load_asset(path)
            if material is None:
                material = tools.create_asset(f'M_{name}_20260924P', ASSET, u.Material, u.MaterialFactoryNew())
                color = mel.create_material_expression(material, u.MaterialExpressionConstant3Vector, -300, 0)
                color.set_editor_property('constant', u.LinearColor(*rgb, 1))
                metal = mel.create_material_expression(material, u.MaterialExpressionConstant, -300, 80)
                metal.set_editor_property('r', float(metallic))
                rough = mel.create_material_expression(material, u.MaterialExpressionConstant, -300, 160)
                rough.set_editor_property('r', float(roughness))
                mel.connect_material_property(color, '', u.MaterialProperty.MP_BASE_COLOR)
                mel.connect_material_property(metal, '', u.MaterialProperty.MP_METALLIC)
                mel.connect_material_property(rough, '', u.MaterialProperty.MP_ROUGHNESS)
                mel.recompile_material(material)
                u.EditorAssetLibrary.save_loaded_asset(material)
            elif name in ('Required', 'Boresight', 'Orbit', 'Belt'):
                for expr in list(mel.get_material_expressions(material)):
                    if getattr(expr, 'constant', None) is not None and hasattr(expr, 'set_editor_property'):
                        try:
                            expr.set_editor_property('constant', u.LinearColor(*rgb, 1))
                        except Exception:
                            pass
                mel.recompile_material(material)
            found[name] = material
        return found

    def _mesh(self, label, mesh, material_name, satellite_fill=False):
        if not mesh.triangles:
            return None
        u = self.u
        actor = self.sub.spawn_actor_from_class(u.DynamicMeshActor, u.Vector(0, 0, 0))
        actor.set_actor_label(label)
        component = actor.get_component_by_class(u.DynamicMeshComponent)
        buffers = u.GeometryScriptSimpleMeshBuffers()
        buffers.set_editor_property('vertices', [u.Vector(*v) for v in mesh.vertices])
        buffers.set_editor_property('triangles', [u.IntVector(*t) for t in mesh.triangles])
        buffers.set_editor_property('normals', [u.Vector(*n) for n in mesh.normals])
        if len(getattr(mesh, 'uvs', [])) == len(mesh.vertices):
            uvs = mesh.uvs
        else:
            uvs = [(0.0, 0.0)] * len(mesh.vertices)
        buffers.set_editor_property('uv0', [u.Vector2D(float(a), float(b)) for a, b in uvs])
        u.GeometryScript_MeshEdits.append_buffers_to_mesh(component.get_dynamic_mesh(), buffers)
        component.set_material(0, self.materials[material_name])
        component.set_collision_enabled(u.CollisionEnabled.NO_COLLISION)
        if satellite_fill:
            self._isolate_fill(component)
        return actor

    def _isolate_fill(self, component):
        """Channel 1 only, so the fill light cannot reach Earth, ocean, vessel, or antenna."""
        try:
            component.set_lighting_channels(True, True, False)
            self.fill_isolated = True
        except Exception:
            self.fill_isolated = False

    def _assembly(self, prefix, meshes):
        actors = []
        isolate = prefix in FILL_AFFECTS
        for material, mesh in meshes.items():
            actors.append(self._mesh(f'{prefix}_{material}', mesh, material, satellite_fill=isolate))
        return actors

    def _hide(self, actor, hidden):
        if actor is None:
            return
        actor.set_is_temporarily_hidden_in_editor(hidden)
        actor.set_actor_hidden_in_game(hidden)

    def _hide_group(self, actors, hidden):
        for actor in actors or []:
            self._hide(actor, hidden)

    def _hide_all(self):
        self._hide(self.actors['EARTH'], True)
        self._hide(self.actors.get('ATMOSPHERE'), True)
        self._hide(self.actors['BELT'], True)
        self._hide(self.actors['EQUATOR'], True)
        self._hide(self.actors.get('STARS'), True)
        self._hide_group(self.actors['GEO'], True)
        self._hide_group(self.actors['LEO'], True)
        self._hide_group(self.actors['MARKER'], True)
        for actor in self.members:
            self._hide(actor, True)
        self._hide(getattr(self, 'fill_light', None), True)

    def _place_group(self, actors, location, rotation=None):
        u = self.u
        for actor in actors or []:
            if actor is None:
                continue
            actor.set_actor_location(u.Vector(*location), False, True)
            if rotation is not None:
                actor.set_actor_rotation(rotation, False)
            self._hide(actor, False)

    def _replace_line(self, key, label, points, material, width):
        self._hide(self.actors.get(key), True)
        if self.actors.get(key) is not None:
            self.sub.destroy_actor(self.actors[key])
        actor = self._mesh(label, ribbon(points, width), material)
        self.actors[key] = actor
        self._hide(actor, False)
        return actor

    def _create_fill_light(self):
        """Directional fill on lighting channel 1. Satellite meshes only."""
        u = self.u
        actor = self.sub.spawn_actor_from_class(u.DirectionalLight, u.Vector(0, 0, 0))
        actor.set_actor_label('SAT_FILL_LIGHT')
        actor.set_actor_rotation(u.Rotator(pitch=-24.0, yaw=42.0, roll=0.0), False)
        component = actor.get_component_by_class(u.DirectionalLightComponent)
        try:
            component.set_editor_property('intensity', 5.5)
            component.set_editor_property('cast_shadows', False)
            component.set_lighting_channels(False, True, False)
        except Exception:
            self.fill_isolated = False
        self.fill_light = actor
        self._hide(actor, True)

    def _text(self, name, location, text, size):
        actor = self.texts[name]
        component = actor.get_component_by_class(self.u.TextRenderComponent)
        component.set_editor_property('text', text)
        component.set_editor_property('world_size', float(size))
        actor.set_actor_location(self.u.Vector(*location), False, True)
        self._hide(actor, False)

    def _apply_simulation_sun(self, presentation):
        """Lazy opt-in material copies: historical readability assets stay intact."""
        instances=getattr(self,'clock_materials',None)
        if presentation is None and instances is None:return
        u=self.u
        if instances is None:
            instances={}
            for actor_key,material_key in (('EARTH','Earth'),('ATMOSPHERE','Atmosphere')):
                source=self.materials[material_key]
                path=ASSET+'/M_'+material_key+'_SimulationClock_NEXT8'
                material=u.load_asset(path)
                if material is None:
                    material=u.EditorAssetLibrary.duplicate_asset(source.get_path_name(),path)
                    library=u.MaterialEditingLibrary
                    parameter=library.create_material_expression(material,u.MaterialExpressionVectorParameter,-600,500)
                    parameter.set_editor_property('parameter_name','SunDirection')
                    parameter.set_editor_property('default_value',u.LinearColor(*PRESENTATION_SUN,1))
                    literal='normalize(float3(%s, %s, %s))' % PRESENTATION_SUN
                    for node in library.get_material_expressions(material):
                        if node.get_class().get_name()!='MaterialExpressionCustom':continue
                        code=node.get_editor_property('code')
                        if literal not in code:continue
                        pin=u.CustomInput();pin.set_editor_property('input_name','SunDirection')
                        node.set_editor_property('inputs',list(node.get_editor_property('inputs'))+[pin])
                        node.set_editor_property('code',code.replace(literal,'normalize(SunDirection)'))
                        library.connect_material_expressions(parameter,'',node,'SunDirection')
                    library.recompile_material(material);u.EditorAssetLibrary.save_loaded_asset(material)
                component=self.actors[actor_key].get_component_by_class(u.DynamicMeshComponent)
                instances[actor_key]=component.create_dynamic_material_instance(0,material)
            self.clock_materials=instances
        direction=presentation['sun_direction_render'] if presentation else PRESENTATION_SUN
        for material in instances.values():
            material.set_vector_parameter_value('SunDirection',u.LinearColor(*direction,1))

    def apply(self, message):
        if message.get('schema_version') != 1:
            raise ValueError('Unsupported bridge schema')
        self._apply_simulation_sun(message.get('earth_presentation'))
        scene = message.get('scene', {})
        mode = resolve_mode(scene.get('space_view_mode', LOCAL_MODE))
        asset = resolve(scene.get('visual_satellite_asset_id'))
        tracking = message['tracking']
        satellite = message.get('satellite') or {}
        self._hide_all()
        if mode == LOCAL_MODE:
            self._apply_local(message, tracking, asset)
        else:
            shot = str((message.get('metadata') or {}).get('review_shot', ''))
            self._apply_overview(satellite, asset, mode, shot)
        if not message.get('scene', {}).get('telemetry_overlay', False):
            self._hide(self.texts['STATUS'], True)
            self._hide(self.texts['ERROR'], True)
            self._hide(self.actors.get('REQUIRED'), True)
            self._hide(self.actors.get('BORESIGHT'), True)
            self._hide(self.actors.get('OVERVIEW_LOS'), True)
            if mode == LOCAL_MODE:
                self._hide_group(self.actors.get('GEO'), True)
                self._hide_group(self.actors.get('LEO'), True)
        self.last = dict(mode=mode, asset=asset, visible=satellite.get('visible', None))
        return asset

    def _mount_origin(self):
        for actor in self.sub.get_all_level_actors():
            if actor.get_actor_label() == 'ANTENNA_MOUNT_ROOT':
                loc = actor.get_actor_location()
                return (float(loc.x), float(loc.y), float(loc.z))
        return None

    def _apply_local(self, message, tracking, asset):
        required = tracking['required_los_ned']
        actual = tracking['actual_boresight_ned']
        origin = (0.0, 0.0, 900.0)
        mount = message.get('satellite', {}).get('antenna_origin_cm')
        if mount is not None:
            origin = tuple(float(v) for v in mount)
        mounted = self._mount_origin()
        if mounted is not None:
            origin = mounted
        sky = sky_offset_cm(required, SKY_RADIUS_CM)
        end_required = tuple(origin[i] + sky[i] for i in range(3))
        bore = sky_offset_cm(actual, SKY_RADIUS_CM)
        end_bore = tuple(origin[i] + bore[i] for i in range(3))
        # Lines only. The generic satellite mesh stays in the overview, not in
        # front of the ship, where it was read as a second floating antenna.
        self._replace_line('REQUIRED', 'SAT_REQUIRED_LOS', [origin, end_required], 'Required', 16.0)
        self._replace_line('BORESIGHT', 'SAT_BORESIGHT', [origin, end_bore], 'Boresight', 9.0)
        self._hide(self.texts['STATUS'], True)
        self._hide(self.texts['ERROR'], True)

    def _apply_overview(self, satellite, asset, mode, shot=''):
        self._hide(self.actors['EARTH'], False)
        if getattr(self, 'fill_isolated', False):
            self._hide(self.fill_light, False)
        self._hide(self.actors.get('ATMOSPHERE'), False)
        self._hide(self.actors['EQUATOR'], False)
        self._hide(self.actors.get('STARS'), False)
        # The true-radius belt fights the not-to-scale overview. The selected
        # orbit ribbon carries the authoritative sample directions.
        self._hide(self.actors['BELT'], True)
        position = satellite.get('position_m')
        if position is None:
            self._text('STATUS', (0, 0, EARTH_RADIUS_RENDER_CM + 400), 'SATELLITE UNKNOWN', 80)
            return
        rendered = presentation_cm(position, mode)
        look = self.u.MathLibrary.find_look_at_rotation(self.u.Vector(*rendered), self.u.Vector(0, 0, 0))
        group = self.actors['GEO'] if asset == GEO_ID else self.actors['LEO']
        self._place_group(group, rendered, look)
        close = shot == '03_GEO_SATELLITE_CLOSE'
        if close:
            scale = 14.0
        elif mode == FOCUS_MODE:
            scale = 16.0
        elif asset == GEO_ID:
            scale = 64.0
        else:
            scale = 68.0
        for actor in group or []:
            if actor is not None:
                actor.set_actor_scale3d(self.u.Vector(scale, scale, scale))
        vessel = satellite.get('vessel_position_m')
        if vessel is not None and mode != FOCUS_MODE:
            self._place_group(self.actors['MARKER'], presentation_cm(vessel, mode))
            for actor in self.actors['MARKER'] or []:
                if actor is not None:
                    actor.set_actor_scale3d(self.u.Vector(40, 40, 40))
        samples = satellite.get('orbit_positions_m') or []
        width = 140.0 if mode == FOCUS_MODE else 420.0
        if len(samples) >= 2:
            points = [presentation_cm(sample, mode) for sample in samples]
            self._replace_line('ORBIT', 'SAT_ORBIT', points, 'Orbit', width)
        members = satellite.get('members') or []
        self._clear_members()
        shown = 0
        if mode != FOCUS_MODE:
            for member in members:
                if member.get('selected'):
                    continue
                if shown >= 80:
                    break
                actor = self._mesh('SAT_MEMBER', build_marker()['Marker'], 'Marker')
                if actor is None:
                    continue
                location = presentation_cm(member['position_m'], mode)
                actor.set_actor_location(self.u.Vector(*location), False, True)
                actor.set_actor_scale3d(self.u.Vector(4, 4, 4))
                self.members.append(actor)
                shown += 1
        if mode != FOCUS_MODE and satellite.get('visible') is True and vessel is not None:
            self._replace_line(
                'OVERVIEW_LOS', 'SAT_OVERVIEW_LOS',
                [presentation_cm(vessel, mode), rendered], 'Required', 80.0)
        else:
            self._hide(self.actors.get('OVERVIEW_LOS'), True)
        if mode == FOCUS_MODE:
            ident = str(satellite.get('id', 'UNKNOWN'))
            lift = 1200.0 if close else 1400.0
            size = 130.0 if close else 180.0
            self._text(
                'STATUS',
                (rendered[0], rendered[1], rendered[2] + lift),
                'Selected satellite\n' + ident + '\nGENERIC VISUAL\nNOT TO SCALE',
                size,
            )
            self._hide(self.texts['ERROR'], True)
        else:
            self._hide(self.texts['STATUS'], True)
            self._hide(self.texts['ERROR'], True)

    def _clear_members(self):
        for actor in self.members:
            self.sub.destroy_actor(actor)
        self.members = []
