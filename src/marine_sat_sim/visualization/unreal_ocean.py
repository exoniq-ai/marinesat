"""Unreal-native GPU wave/foam visualization. No scientific dependencies.

One nonuniform native mesh, no wake cards or rectangular wake planes. Parameters
are one-way presentation inputs, not a numerical ocean/CFD equivalence claim.
"""
import math
from pathlib import Path

ASSET_ROOT='/Game/MarineSat/RuntimeOceanV2'
# Visual displacement only. Hs is clamped to 8 m in update(); bounds must cover that.
WAVE_BOUNDS_CM = 1200.


def horizon_radius_cm(index, count=192):
    """Grid radius in centimetres. Dense around the vessel, then a short horizon.

    The previous curve reached about 30 km with multi-kilometre outer edges.
    Those edges crossed the view far plane and, on a zero-thickness mesh,
    rasterised as the vertical blue curtain beside the hull. Wave parameters
    are not used here.
    """
    t = 2. * index / count - 1.
    a = abs(t)
    if a <= 0.62:
        metres = 500. * (a / 0.62)
    else:
        u = (a - 0.62) / 0.38
        metres = 500. + 3500. * (u * u * (3. - 2. * u))
    return math.copysign(metres * 100., t)


class NativeOcean:
    def __init__(self,u):
        self.u=u
        self.material=None;self.actor=None;self.instance=None
        self.last=None

    def build(self):
        u=self.u;mel=u.MaterialEditingLibrary
        tools=u.AssetToolsHelpers.get_asset_tools()
        material=u.load_asset(ASSET_ROOT+'/M_ParameterLinkedOcean')
        shader=Path(__file__).with_name('ocean_surface.hlsl').read_text()
        if material is not None:
            self._refresh_shader(u, mel, material, shader)
        if material is None:
            material=tools.create_asset('M_ParameterLinkedOcean',ASSET_ROOT,u.Material,u.MaterialFactoryNew())
            material.set_editor_property('two_sided',True)
            material.set_editor_property('tangent_space_normal',False)
            nodes={}
            defaults=dict(Hs=1.,Tp=7.,Heading=0.,Speed=0.,Seconds=0.,Yaw=0.,Length=135.84,Beam=22.63)
            for name,value in defaults.items():
                node=mel.create_material_expression(material,u.MaterialExpressionScalarParameter)
                node.set_editor_property('parameter_name',name);node.set_editor_property('default_value',value)
                nodes[name]=node
            ship=mel.create_material_expression(material,u.MaterialExpressionVectorParameter)
            ship.set_editor_property('parameter_name','Ship');nodes['Ship']=ship
            nodes['Position']=mel.create_material_expression(material,u.MaterialExpressionWorldPosition)
            nodes['Camera']=mel.create_material_expression(material,u.MaterialExpressionCameraPositionWS)
            for mode,prop in ((0,u.MaterialProperty.MP_WORLD_POSITION_OFFSET),(1,u.MaterialProperty.MP_NORMAL),
                              (2,u.MaterialProperty.MP_BASE_COLOR),(3,u.MaterialProperty.MP_ROUGHNESS)):
                node=mel.create_material_expression(material,u.MaterialExpressionCustom)
                node.set_editor_property('code',shader)
                node.set_editor_property('output_type',u.CustomMaterialOutputType.CMOT_FLOAT3)
                inputs=[]
                for name in (*nodes,'Mode'):
                    item=u.CustomInput();item.set_editor_property('input_name',name);inputs.append(item)
                node.set_editor_property('inputs',inputs)
                for name,source in nodes.items():
                    if not mel.connect_material_expressions(source,'',node,name):raise RuntimeError('Ocean input '+name)
                constant=mel.create_material_expression(material,u.MaterialExpressionConstant)
                constant.set_editor_property('r',float(mode));mel.connect_material_expressions(constant,'',node,'Mode')
                if not mel.connect_material_property(node,'',prop):raise RuntimeError('Ocean material output')
            spec=mel.create_material_expression(material,u.MaterialExpressionConstant)
            spec.set_editor_property('r',0.255)  # water dielectric ~2% F0 in UE's specular convention
            mel.connect_material_property(spec,'',u.MaterialProperty.MP_SPECULAR)
            mel.recompile_material(material)
            if not u.EditorAssetLibrary.save_loaded_asset(material):raise RuntimeError('Ocean material save failed')
        self.material=material
        self.sub=u.get_editor_subsystem(u.EditorActorSubsystem)
        # Preserve old assets and actors, deactivate their visible representations.
        old={'VISUAL_OCEAN','WaterZone','VISUAL_OCEAN_PLANE','ocean_surface','bow_foam',
             'wake_irregular','stern_foam','foam_blobs','visual_kelvin_wake','visual_hull_side_wash',
             'PARAMETER_LINKED_VISUAL_OCEAN'}
        for actor in self.sub.get_all_level_actors():
            if actor.get_actor_label() in old:
                actor.set_is_temporarily_hidden_in_editor(True);actor.set_actor_hidden_in_game(True)
        self.actor=self.sub.spawn_actor_from_class(u.DynamicMeshActor,u.Vector(0,0,0))
        self.actor.set_actor_label('PARAMETER_LINKED_VISUAL_OCEAN')
        component=self.actor.get_component_by_class(u.DynamicMeshComponent)
        mesh=component.get_dynamic_mesh()
        # 192^2 cells, 73,728 triangles. Dense through 500 m, horizon at 4 km.
        n=192
        vertices=[u.Vector(horizon_radius_cm(x,n),horizon_radius_cm(y,n),0) for y in range(n+1) for x in range(n+1)]
        # Unreferenced vertices give the flat grid vertical bounds so wave offset
        # is not culled. They are not triangles and do not form a skirt.
        vertices.append(u.Vector(0, 0, WAVE_BOUNDS_CM))
        vertices.append(u.Vector(0, 0, -WAVE_BOUNDS_CM))
        triangles=[]
        for y in range(n):
            for x in range(n):
                a=y*(n+1)+x;b=a+1;c=a+n+1;d=c+1
                triangles.extend((u.IntVector(a,b,d),u.IntVector(a,d,c)))
        buffers=u.GeometryScriptSimpleMeshBuffers()
        buffers.set_editor_property('vertices',vertices)
        buffers.set_editor_property('triangles',triangles)
        buffers.set_editor_property('normals',[u.Vector(0,0,1)]*len(vertices))
        buffers.set_editor_property('uv0',[u.Vector2D(v.x/10000,v.y/10000) for v in vertices])
        u.GeometryScript_MeshEdits.append_buffers_to_mesh(mesh,buffers)
        component.set_material(0,material)
        component.set_cast_shadow(False)
        component.set_collision_enabled(u.CollisionEnabled.NO_COLLISION)
        component.set_bounds_scale(2.)
        self.instance=component.create_dynamic_material_instance(0,material)
        self.triangles=len(triangles)
        return self

    def _refresh_shader(self, u, mel, material, shader):
        try:
            expressions = list(mel.get_material_expressions(material))
        except Exception:
            return
        customs = []
        for expr in expressions:
            try:
                code = expr.get_editor_property('code')
            except Exception:
                continue
            if isinstance(code, str):
                customs.append((expr, code))
        if not customs or any('WATER_CONTACT_20260924' in code for _expr, code in customs):
            return
        for expr, _code in customs:
            expr.set_editor_property('code', shader)
        mel.recompile_material(material)
        try:
            u.EditorAssetLibrary.save_loaded_asset(material)
        except Exception:
            pass

    def update(self,message,speed_override=None):
        vessel=message['vessel'];ocean=message['ocean_visual']
        velocity=vessel.get('linear_velocity_ned_m_s',(0,0,0))
        speed=math.hypot(float(velocity[0]),float(velocity[1])) if speed_override is None else float(speed_override)
        pose=vessel['position_ned_m'];yaw=float(vessel.get('yaw_rad',0.))
        asset=message.get('scene',{}).get('visual_vessel_asset_id','')
        length,beam=(135.84,22.63) if asset.endswith('v3') else (31.03,9.78) if asset.endswith('v2') else (17.,5.44)
        values=dict(Hs=max(0.,min(8.,float(ocean['Hs_m']))),Tp=max(2.,float(ocean['Tp_s'])),
                    Heading=float(ocean['heading_rad']),Speed=max(0.,min(25.,speed)),
                    Seconds=float(message['simulation_time_s']),Yaw=yaw,Length=length,Beam=beam)
        if not all(math.isfinite(v) for v in values.values()):raise ValueError('Nonfinite ocean parameters')
        # Visual foam decays after slowing/stopping, using simulation time only.
        # Scrubbing backward resets history; no scientific velocity is edited.
        wake_speed=values['Speed']
        if self.last is not None and values['Seconds']>=self.last['Seconds']:
            delta=values['Seconds']-self.last['Seconds']
            wake_speed+=max(0.,self.last['WakeSpeed']-wake_speed)*math.exp(-delta/6.)
        for name,value in values.items():
            self.instance.set_scalar_parameter_value(name,wake_speed if name=='Speed' else value)
        self.instance.set_vector_parameter_value('Ship',self.u.LinearColor(float(pose[0]),float(pose[1]),0,0))
        self.actor.set_actor_location(self.u.Vector(float(pose[0])*100,float(pose[1])*100,0),False,True)
        self.last=dict(values,mapping='PARAMETER_LINKED_VISUAL_OCEAN',scientific_equality=False,
                       speed_override=speed_override,WakeSpeed=wake_speed)
