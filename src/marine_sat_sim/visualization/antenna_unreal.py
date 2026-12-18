"""Unreal presentation for the project-original maritime VSAT. Visual only.

Builds Codex geometry once. AZ/EL follow actual plant degrees. The mount is an
adapter on the existing authoritative vessel root, never a merged ship mesh.
"""
from .antenna_geometry import HIERARCHY, MATERIALS, RADOME_RADIUS, build_assembly
from .antenna_runtime import LEGACY_ID, NEW_ID
from .vessel_runtime import IDS

ASSET_ROOT = '/Game/MarineSat/AntennaV1'
# Historical preview offsets only; NOT used by the live geometry-derived mount.
MOUNTS_CM = {
    IDS[0]: (0., 0., 620.),
    IDS[1]: (0., 0., 980.),
    IDS[2]: (-800., 0., 658.),
}
# Hardware inside the radome. Deck cables and the pedestal cabinet stay outside.
MECHANISM = {
    'AZ_BEARING_HOUSING', 'AZ_DRIVE_HOUSING', 'ROTATING_PLATFORM', 'ELEVATION_SUPPORT',
    'DISH_BACK_STRUCTURE', 'PARABOLIC_REFLECTOR', 'FEED_SUPPORT', 'FEED_HORN', 'RF_ELECTRONICS',
}
STATIC_WITH_RADOME = {'PEDESTAL_BASE', 'DECK_MOUNT', 'RADOME', 'ANTENNA_MOUNT_ROOT'}


def _legacy_placeholder(label):
    """Old map placeholders only. New hierarchy labels start with ANTENNA_ or ANT_."""
    if label.startswith('ANTENNA_') or label.startswith('ANT_'):
        return False
    low = label.lower()
    return low.startswith('ant_') or 'antenna' in low or label in ('AzimuthStage', 'ElevationStage')


def _indexed_meshes(labels):
    groups = sorted(HIERARCHY, key=len, reverse=True)
    found = []
    for label, actor in labels.items():
        if not label.startswith('ANT_'):
            continue
        rest = label[4:]
        for group in groups:
            if rest.startswith(group + '_'):
                found.append((group, actor))
                break
    return found


def _material_expressions(unreal, material):
    try:
        return unreal.MaterialEditingLibrary.get_material_expressions(material)
    except Exception:
        return []


def _material_has_parameter(unreal, material, name):
    return any(getattr(expr, 'parameter_name', None) == name for expr in _material_expressions(unreal, material))


def _material_is_current(unreal, material):
    if not _material_has_parameter(unreal, material, 'NormalScale'):
        return False
    return any('POLISH_20260923B' in (getattr(expr, 'code', None) or '') for expr in _material_expressions(unreal, material))


def _label_parts(label):
    rest = label[4:]
    for group in sorted(HIERARCHY, key=len, reverse=True):
        prefix = group + '_'
        if rest.startswith(prefix):
            return group, rest[len(prefix):]
    return None, None


_SURFACE_CODE = """
// POLISH_20260923B project-original value noise. No nested functions, no texture sample.
float3 q = Position.xyz * 0.55;
float2 i = floor(q.xy);
float2 f = frac(q.xy);
f = f * f * (3.0 - 2.0 * f);
float a = frac(sin(dot(i, float2(127.1, 311.7))) * 43758.5453);
float b = frac(sin(dot(i + float2(1.0, 0.0), float2(127.1, 311.7))) * 43758.5453);
float c = frac(sin(dot(i + float2(0.0, 1.0), float2(127.1, 311.7))) * 43758.5453);
float d = frac(sin(dot(i + float2(1.0, 1.0), float2(127.1, 311.7))) * 43758.5453);
float n1 = lerp(lerp(a, b, f.x), lerp(c, d, f.x), f.y);
float2 i2 = floor(q.yz + 19.2);
float2 f2 = frac(q.yz + 19.2);
f2 = f2 * f2 * (3.0 - 2.0 * f2);
float a2 = frac(sin(dot(i2, float2(269.5, 183.3))) * 43758.5453);
float b2 = frac(sin(dot(i2 + float2(1.0, 0.0), float2(269.5, 183.3))) * 43758.5453);
float c2 = frac(sin(dot(i2 + float2(0.0, 1.0), float2(269.5, 183.3))) * 43758.5453);
float d2 = frac(sin(dot(i2 + float2(1.0, 1.0), float2(269.5, 183.3))) * 43758.5453);
float n2 = lerp(lerp(a2, b2, f2.x), lerp(c2, d2, f2.x), f2.y);
float2 i3 = floor(q.xz * 0.22);
float2 f3 = frac(q.xz * 0.22);
f3 = f3 * f3 * (3.0 - 2.0 * f3);
float a3 = frac(sin(dot(i3, float2(419.2, 371.9))) * 43758.5453);
float b3 = frac(sin(dot(i3 + float2(1.0, 0.0), float2(419.2, 371.9))) * 43758.5453);
float c3 = frac(sin(dot(i3 + float2(0.0, 1.0), float2(419.2, 371.9))) * 43758.5453);
float d3 = frac(sin(dot(i3 + float2(1.0, 1.0), float2(419.2, 371.9))) * 43758.5453);
float cavity = lerp(lerp(a3, b3, f3.x), lerp(c3, d3, f3.x), f3.y);
float rough = saturate(Roughness + (n1 - 0.5) * 0.10 * Detail - cavity * 0.04 * Detail);
RoughOut = rough;
return normalize(float3((n1 - 0.5) * NormalScale, (n2 - 0.5) * NormalScale, 1.0));
"""


def _build_marine_material(unreal, mel, master):
    """Project-original procedural detail. No external texture package."""
    u = unreal
    master.set_editor_property('two_sided', False)
    color = mel.create_material_expression(master, u.MaterialExpressionVectorParameter, -500, -80)
    color.set_editor_property('parameter_name', 'BaseColor')
    color.set_editor_property('default_value', u.LinearColor(0.5, 0.5, 0.48, 1))
    metal = mel.create_material_expression(master, u.MaterialExpressionScalarParameter, -500, 80)
    metal.set_editor_property('parameter_name', 'Metallic')
    metal.set_editor_property('default_value', 0.12)
    rough = mel.create_material_expression(master, u.MaterialExpressionScalarParameter, -500, 180)
    rough.set_editor_property('parameter_name', 'Roughness')
    rough.set_editor_property('default_value', 0.5)
    detail = mel.create_material_expression(master, u.MaterialExpressionScalarParameter, -500, 280)
    detail.set_editor_property('parameter_name', 'Detail')
    detail.set_editor_property('default_value', 0.5)
    scale = mel.create_material_expression(master, u.MaterialExpressionScalarParameter, -500, 380)
    scale.set_editor_property('parameter_name', 'NormalScale')
    scale.set_editor_property('default_value', 0.08)
    specular = mel.create_material_expression(master, u.MaterialExpressionScalarParameter, -500, 480)
    specular.set_editor_property('parameter_name', 'Specular')
    specular.set_editor_property('default_value', 0.4)
    position = mel.create_material_expression(master, u.MaterialExpressionWorldPosition, -500, 580)
    surface = mel.create_material_expression(master, u.MaterialExpressionCustom, -120, 280)
    surface.set_editor_property('code', _SURFACE_CODE)
    surface.set_editor_property('output_type', u.CustomMaterialOutputType.CMOT_FLOAT3)
    extra = u.CustomOutput()
    extra.set_editor_property('output_name', 'RoughOut')
    extra.set_editor_property('output_type', u.CustomMaterialOutputType.CMOT_FLOAT1)
    surface.set_editor_property('additional_outputs', [extra])
    inputs = []
    for input_name in ('Position', 'Roughness', 'Detail', 'NormalScale'):
        item = u.CustomInput()
        item.set_editor_property('input_name', input_name)
        inputs.append(item)
    surface.set_editor_property('inputs', inputs)
    for source, input_name in ((position, 'Position'), (rough, 'Roughness'), (detail, 'Detail'), (scale, 'NormalScale')):
        if not mel.connect_material_expressions(source, '', surface, input_name):
            raise RuntimeError('Antenna material input ' + input_name)
    mel.connect_material_property(color, '', u.MaterialProperty.MP_BASE_COLOR)
    mel.connect_material_property(metal, '', u.MaterialProperty.MP_METALLIC)
    mel.connect_material_property(specular, '', u.MaterialProperty.MP_SPECULAR)
    mel.connect_material_property(surface, '', u.MaterialProperty.MP_NORMAL)
    mel.connect_material_property(surface, 'RoughOut', u.MaterialProperty.MP_ROUGHNESS)
    mel.recompile_material(master)


class UnrealAntennaBackend:
    def __init__(self, unreal, vessel_backend=None):
        self.u = unreal
        self.vessel_backend = vessel_backend
        self.mount_adapters = {}
        self.actors = {}
        self.meshes = []
        self.legacy = []
        self.built = False
        self.vessel_root = None

    def prepare(self):
        if self.built:
            return
        u = self.u
        self.sub = u.get_editor_subsystem(u.EditorActorSubsystem)
        labels = {a.get_actor_label(): a for a in self.sub.get_all_level_actors()}
        self.vessel_root = labels.get('MARINESAT_AUTHORITATIVE_VISUAL_ROOT')
        self.legacy = [a for a in labels.values() if _legacy_placeholder(a.get_actor_label())]
        if 'ANTENNA_MOUNT_ROOT' in labels:
            self.actors = {name: labels[name] for name in HIERARCHY if name in labels}
            self.meshes = _indexed_meshes(labels)
            self.built = len(self.actors) == len(HIERARCHY) and bool(self.meshes)
            if self.built:
                # The saved level keeps the previous scalar materials and the
                # coarser radome shell. Reassign materials and replace only
                # the radome meshes. Hierarchy and mechanism geometry stay.
                self._refresh_existing()
                self._restore_hierarchy()
                self._hide_legacy()
                return
        self._materials()
        assembly = build_assembly()
        for name, (parent, loc) in HIERARCHY.items():
            actor = self.sub.spawn_actor_from_class(u.TargetPoint, u.Vector(0, 0, 0))
            actor.set_actor_label(name)
            self._movable(actor)
            self.actors[name] = actor
        for name, (parent, loc) in HIERARCHY.items():
            actor = self.actors[name]
            if parent:
                self._attach(actor, self.actors[parent])
            actor.set_actor_relative_location(u.Vector(*loc), False, True)
            actor.set_actor_relative_rotation(u.Rotator(pitch=0, yaw=0, roll=0), False, True)
        if self.vessel_root is not None:
            self._attach(self.actors['ANTENNA_MOUNT_ROOT'], self.vessel_root)
        for (group, material), mesh in assembly.meshes.items():
            if not mesh.triangles:
                continue
            self.meshes.append((group, self._spawn_mesh(group, material, mesh)))
        self.built = True
        self._restore_hierarchy()
        self._hide_legacy()
        self.radome(False)

    def _spawn_mesh(self, group, material, mesh):
        u = self.u
        actor = self.sub.spawn_actor_from_class(u.DynamicMeshActor, u.Vector(0, 0, 0))
        actor.set_actor_label(f'ANT_{group}_{material}')
        self._movable(actor)
        self._attach(actor, self.actors[group])
        actor.set_actor_relative_location(u.Vector(0, 0, 0), False, True)
        component = actor.get_component_by_class(u.DynamicMeshComponent)
        buffers = u.GeometryScriptSimpleMeshBuffers()
        buffers.set_editor_property('vertices', [u.Vector(*v) for v in mesh.vertices])
        buffers.set_editor_property('triangles', [u.IntVector(*t) for t in mesh.triangles])
        buffers.set_editor_property('normals', [u.Vector(*n) for n in mesh.normals])
        buffers.set_editor_property('uv0', [u.Vector2D(0, 0)] * len(mesh.vertices))
        u.GeometryScript_MeshEdits.append_buffers_to_mesh(component.get_dynamic_mesh(), buffers)
        component.set_material(0, self.materials[material])
        component.set_collision_enabled(u.CollisionEnabled.NO_COLLISION)
        return actor

    def _restore_hierarchy(self):
        """One local hierarchy, including reused saved actors; no world offsets."""
        u=self.u
        for name,(parent,location) in HIERARCHY.items():
            actor=self.actors[name]
            self._movable(actor)
            if parent:
                self._attach(actor,self.actors[parent])
                actor.set_actor_relative_location(u.Vector(*location),False,True)
                actor.set_actor_relative_rotation(u.Rotator(pitch=0,yaw=0,roll=0),False,True)
                actor.set_actor_relative_scale3d(u.Vector(1,1,1))
        for group,actor in self.meshes:
            self._attach(actor,self.actors[group])
            actor.set_actor_relative_location(u.Vector(0,0,0),False,True)
            actor.set_actor_relative_rotation(u.Rotator(pitch=0,yaw=0,roll=0),False,True)
            actor.set_actor_relative_scale3d(u.Vector(1,1,1))

    def _refresh_existing(self):
        """Apply the marine material set to actors already stored in the level."""
        self._materials()
        u = self.u
        kept = []
        for group, actor in self.meshes:
            if group == 'RADOME':
                self.sub.destroy_actor(actor)
                continue
            _group, material_name = _label_parts(actor.get_actor_label())
            component = actor.get_component_by_class(u.DynamicMeshComponent)
            if component is not None and material_name in self.materials:
                component.set_material(0, self.materials[material_name])
            kept.append((group, actor))
        self.meshes = kept
        assembly = build_assembly()
        for (group, material), mesh in assembly.meshes.items():
            if group != 'RADOME' or not mesh.triangles:
                continue
            self.meshes.append((group, self._spawn_mesh(group, material, mesh)))
        self.radome(False)

    def _materials(self):
        u = self.u
        mel = u.MaterialEditingLibrary
        tools = u.AssetToolsHelpers.get_asset_tools()
        master_path = ASSET_ROOT + '/M_AntennaMarine_NEXT8'
        master = u.load_asset(master_path)
        if master is None:
            master = tools.create_asset('M_AntennaMarine_NEXT8', ASSET_ROOT, u.Material, u.MaterialFactoryNew())
            if master is None:raise RuntimeError('Cannot create isolated NEXT8 antenna material')
            _build_marine_material(u, mel, master)
            if not u.EditorAssetLibrary.save_loaded_asset(master):
                raise RuntimeError('Antenna material save failed')
        self.materials = {}
        for name, (rgb, metallic, roughness, detail, normal_scale) in MATERIALS.items():
            path = f'{ASSET_ROOT}/MI_NEXT8_{name}'
            instance = u.load_asset(path)
            if instance is None:
                instance = tools.create_asset(f'MI_NEXT8_{name}', ASSET_ROOT, u.MaterialInstanceConstant, u.MaterialInstanceConstantFactoryNew())
            instance.set_editor_property('parent', master)
            mel.set_material_instance_vector_parameter_value(instance, 'BaseColor', u.LinearColor(*rgb, 1))
            mel.set_material_instance_scalar_parameter_value(instance, 'Metallic', float(metallic))
            mel.set_material_instance_scalar_parameter_value(instance, 'Roughness', float(roughness))
            mel.set_material_instance_scalar_parameter_value(instance, 'Detail', float(detail))
            mel.set_material_instance_scalar_parameter_value(instance, 'NormalScale', float(normal_scale))
            specular = 0.0 if name == 'Radome' else 0.42
            mel.set_material_instance_scalar_parameter_value(instance, 'Specular', specular)
            u.EditorAssetLibrary.save_loaded_asset(instance)
            self.materials[name] = instance

    def _movable(self, actor):
        u = self.u
        for component in actor.get_components_by_class(u.SceneComponent):
            component.set_mobility(u.ComponentMobility.MOVABLE)
            component.set_editor_property('absolute_location',False)
            component.set_editor_property('absolute_rotation',False)
            component.set_editor_property('absolute_scale',False)
        for component in actor.get_components_by_class(u.PrimitiveComponent):
            component.set_simulate_physics(False)
            component.set_collision_enabled(u.CollisionEnabled.NO_COLLISION)

    def _attach(self, child, parent):
        rule = self.u.AttachmentRule.KEEP_RELATIVE
        child.attach_to_actor(parent, '', rule, rule, rule, False)

    def _hide_legacy(self):
        """Retain saved-scene fallback geometry, but give visibility to one owner."""
        for actor in list(self.legacy):
            actor.set_is_temporarily_hidden_in_editor(True)
            actor.set_actor_hidden_in_game(True)

    def activate(self, asset_id):
        self.active = asset_id
        show_new = asset_id in (NEW_ID,LEGACY_ID)  # legacy catalog ID aliases this assembly
        root = self.actors.get('ANTENNA_MOUNT_ROOT')
        if root is not None:
            root.set_is_temporarily_hidden_in_editor(not show_new)
            root.set_actor_hidden_in_game(not show_new)
        for actor in self.legacy:
            actor.set_is_temporarily_hidden_in_editor(True)
            actor.set_actor_hidden_in_game(True)
        if not show_new:
            for _group, actor in self.meshes:
                actor.set_is_temporarily_hidden_in_editor(True)
                actor.set_actor_hidden_in_game(True)

    def mount(self, vessel_id):
        from .mount_adapter import reviewed_mount
        if self.vessel_backend is None:
            raise RuntimeError('Vessel visual backend required for a geometry-derived mount')
        if not self.vessel_backend.available(vessel_id):
            vessel_id=IDS[0]
        if vessel_id not in self.mount_adapters:
            self.mount_adapters[vessel_id] = reviewed_mount(self.u,self.vessel_backend,vessel_id)
        adapter = self.mount_adapters[vessel_id]
        offset = adapter['translation_cm']
        root = self.actors['ANTENNA_MOUNT_ROOT']
        self.vessel_root = self.vessel_backend.roots[vessel_id]
        if root.get_attach_parent_actor() != self.vessel_root:
            self._attach(root, self.vessel_root)
        root.set_actor_relative_location(self.u.Vector(*offset), False, True)
        pitch,yaw,roll=adapter['rotation_deg']
        root.set_actor_relative_rotation(self.u.Rotator(pitch=pitch,yaw=yaw,roll=roll),False,True)
        root.set_actor_relative_scale3d(self.u.Vector(1,1,1))
        self.mount_cm = offset
        self.mount_adapter = adapter
        self._hide_legacy()

    def pose(self, AZIMUTH_STAGE, ELEVATION_STAGE):
        az = self.actors['AZIMUTH_STAGE']
        el = self.actors['ELEVATION_STAGE']
        az.set_actor_relative_rotation(self.u.Rotator(
            pitch=AZIMUTH_STAGE['pitch_deg'], yaw=AZIMUTH_STAGE['yaw_deg'], roll=AZIMUTH_STAGE['roll_deg']), False, True)
        el.set_actor_relative_rotation(self.u.Rotator(
            pitch=ELEVATION_STAGE['pitch_deg'], yaw=ELEVATION_STAGE['yaw_deg'], roll=ELEVATION_STAGE['roll_deg']), False, True)
        self.last_pose = dict(AZIMUTH_STAGE=AZIMUTH_STAGE, ELEVATION_STAGE=ELEVATION_STAGE)

    def radome(self, visible):
        if not isinstance(visible, bool):
            raise ValueError('radome_visible must be boolean')
        for group, actor in self.meshes:
            if group == 'RADOME':
                hidden = not visible
            elif group in MECHANISM:
                hidden = visible
            else:
                hidden = False
            actor.set_is_temporarily_hidden_in_editor(hidden)
            actor.set_actor_hidden_in_game(hidden)
        self.radome_visible = visible

    def presentation_visibility(self, radome_visible):
        """One visibility policy for both catalog IDs and all presentation modes."""
        self.radome(radome_visible)
        self._hide_legacy()

    def show_overlap(self):
        """Diagnostic only. Shows the radome and the mechanism together."""
        for _group, actor in self.meshes:
            actor.set_is_temporarily_hidden_in_editor(False)
            actor.set_actor_hidden_in_game(False)

    def component_bindings(self, bindings):
        """Stable-ID generic housings, split from original batched geometry once."""
        import json
        from .component_identity import IDENTITIES
        from .antenna_geometry import Mesh
        signature=json.dumps(bindings,sort_keys=True)
        if signature==getattr(self,'binding_signature',None):return
        u=self.u
        cache=getattr(self,'component_cache',None)
        if bindings and cache is None:
            assembly=build_assembly(component_parts=True)
            groups={group for role,group,material in assembly.components}
            cache=dict(originals=[(g,a) for g,a in self.meshes if g in groups],replacements=[],identities={})
            for (group,material),mesh in assembly.meshes.items():
                if group in groups:cache['replacements'].append((group,self._spawn_mesh(group,material,mesh)))
            # Explicit generic sensor placeholders; not measured installation geometry.
            for role,center in (('imu',(-61,48,24)),('current_sensor',(-61,-47,26))):
                mesh=Mesh();mesh.box(center,(16,12,10),1)
                assembly.components[role,'ANTENNA_MOUNT_ROOT','RFMatte']=mesh
            for (role,group,material),mesh in assembly.components.items():
                center=tuple((min(v[i] for v in mesh.vertices)+max(v[i] for v in mesh.vertices))/2 for i in range(3))
                mesh.vertices=[tuple(v[i]-center[i] for i in range(3)) for v in mesh.vertices]
                actor=self._spawn_mesh(group,material,mesh)
                actor.set_actor_label('MARINESAT_'+IDENTITIES[role]+'_'+material)
                actor.set_editor_property('tags',[u.Name(IDENTITIES[role]),u.Name('GENERIC_VISUAL')])
                actor.set_actor_relative_location(u.Vector(*center),False,True)
                component=actor.get_component_by_class(u.DynamicMeshComponent)
                dynamic=component.create_dynamic_material_instance(0,component.get_material(0))
                cache['identities'].setdefault(IDENTITIES[role],[]).append((actor,dynamic))
                cache['replacements'].append((group,actor))
            self.component_cache=cache
        if cache is not None:
            active={actor for group,actor in cache['originals']+cache['replacements']}
            self.meshes=[(group,actor) for group,actor in self.meshes if actor not in active]
            self.meshes+=cache['replacements'] if bindings else cache['originals']
            for group,actor in cache['originals']:
                actor.set_actor_hidden_in_game(bool(bindings));actor.set_is_temporarily_hidden_in_editor(bool(bindings))
            for group,actor in cache['replacements']:
                actor.set_actor_hidden_in_game(not bool(bindings));actor.set_is_temporarily_hidden_in_editor(not bool(bindings))
            for role,binding in bindings.items():
                identity=IDENTITIES.get(role)
                color=binding.get('color','#668b9e').lstrip('#')
                rgb=tuple(int(color[i:i+2],16)/255 for i in (0,2,4))
                scale=binding.get('generic',{}).get('scale',(1.,1.,1.))
                for actor,material in cache['identities'].get(identity,[]):
                    actor.set_actor_scale3d(u.Vector(*scale))
                    material.set_vector_parameter_value('BaseColor',u.LinearColor(*rgb,1))
            self.component_actors=cache['identities']
            self.radome(getattr(self,'radome_visible',False))
        self.binding_signature=signature
        self.binding_colors={IDENTITIES[role]:b.get('color','#668b9e') for role,b in bindings.items()}
        self.binding_originals={} if not bindings else cache['identities']
        self.binding_status={role:dict(component_id=b['component_id'],status=b['status'],geometry_matched=False)
                             for role,b in bindings.items()}

    def select_component(self,identity):
        for key,entries in getattr(self,'component_actors',{}).items():
            for actor,material in entries:
                component=actor.get_component_by_class(self.u.DynamicMeshComponent)
                component.set_render_custom_depth(key==identity)
                color=getattr(self,'binding_colors',{}).get(key,'#668b9e').lstrip('#')
                rgb=(.02,.65,1.) if key==identity else tuple(int(color[i:i+2],16)/255 for i in (0,2,4))
                material.set_vector_parameter_value('BaseColor',self.u.LinearColor(*rgb,1))
        self.selected_component_id=identity

    def snapshot(self):
        def relative(actor):
            root = actor.get_editor_property('root_component')
            return root.get_editor_property('relative_rotation')
        az = relative(self.actors['AZIMUTH_STAGE'])
        el = relative(self.actors['ELEVATION_STAGE'])
        return dict(
            mount_adapter=getattr(self,'mount_adapter',None),
            ownership=self.ownership_audit(),
            asset=getattr(self, 'active', None),
            mount_cm=getattr(self, 'mount_cm', None),
            azimuth_yaw=float(az.yaw), elevation_pitch=float(el.pitch),
            radome_visible=getattr(self, 'radome_visible', False),
            radome_radius_cm=RADOME_RADIUS,
            parent=None if self.actors['ANTENNA_MOUNT_ROOT'].get_attach_parent_actor() is None
            else self.actors['ANTENNA_MOUNT_ROOT'].get_attach_parent_actor().get_actor_label(),
        )

    def ownership_audit(self):
        u=self.u
        mount=self.actors['ANTENNA_MOUNT_ROOT']
        adapter=getattr(self,'mount_adapter',None)
        def vec(v):return [float(v.x),float(v.y),float(v.z)]
        transforms={}
        for name in ('ANTENNA_MOUNT_ROOT','AZIMUTH_STAGE','ELEVATION_STAGE','RADOME'):
            actor=self.actors[name];component=actor.get_editor_property('root_component')
            parent=actor.get_attach_parent_actor()
            transforms[name]=dict(parent=None if parent is None else parent.get_actor_label(),
                relative_location_cm=vec(component.get_editor_property('relative_location')),
                relative_rotation=str(component.get_editor_property('relative_rotation')),
                world_transform=str(actor.get_actor_transform()))
        checks={}
        checks['expected_mount_parent']=mount.get_attach_parent_actor()==self.vessel_root and self.vessel_root is not None
        checks['geometry_derived_vessel_local_mount']=bool(adapter and adapter['coordinate_space']=='VESSEL_VISUAL_ROOT_LOCAL')
        legacy=[dict(name=a.get_actor_label(),visible=not a.is_temporarily_hidden_in_editor()) for a in self.legacy]
        checks['one_visible_assembly']=any(not a.is_temporarily_hidden_in_editor() for _,a in self.meshes) and not any(a['visible'] for a in legacy)
        if adapter and self.vessel_root:
            expected=u.MathLibrary.transform_location(self.vessel_root.get_actor_transform(),u.Vector(*adapter['translation_cm']))
            actual=mount.get_actor_location()
            checks['vessel_motion_inherited_once']=sum((a-b)**2 for a,b in zip(vec(expected),vec(actual)))<1e-6
            checks['local_mount_unchanged']=all(abs(a-b)<1e-5 for a,b in zip(transforms['ANTENNA_MOUNT_ROOT']['relative_location_cm'],adapter['translation_cm']))
            relative=mount.get_editor_property('root_component').get_editor_property('relative_rotation')
            checks['surface_rotation_inherited_once']=all(abs((a-b+180)%360-180)<.001 for a,b in
                zip((relative.pitch,relative.yaw,relative.roll),adapter['rotation_deg']))
        for stage,key in (('AZIMUTH_STAGE','yaw_deg'),('ELEVATION_STAGE','pitch_deg')):
            actor=self.actors[stage];parent,location=HIERARCHY[stage]
            rot=actor.get_editor_property('root_component').get_editor_property('relative_rotation')
            expected=getattr(self,'last_pose',{}).get(stage)
            actual={'pitch_deg':rot.pitch,'yaw_deg':rot.yaw,'roll_deg':rot.roll}
            checks[stage+'_actual_relative_pose']=bool(expected and all(abs((actual[k]-expected[k]+180)%360-180)<.001 for k in actual)
                and actor.get_attach_parent_actor()==self.actors[parent]
                and all(abs(a-b)<1e-5 for a,b in zip(transforms[stage]['relative_location_cm'],location)))
        return dict(status='PASS' if checks and all(checks.values()) else 'FAIL',checks=checks,
            transforms=transforms,legacy_actors=legacy,
            vessel_visual_root=None if self.vessel_root is None else self.vessel_root.get_actor_label())
