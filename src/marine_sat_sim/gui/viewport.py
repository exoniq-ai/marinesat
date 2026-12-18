"""Replaceable Qt Quick 3D renderer: consumes application snapshots only."""
from pathlib import Path
import numpy as np
from PySide6.QtCore import QObject,Signal,Property,QUrl,QByteArray,Slot,QSize
from PySide6.QtGui import QVector3D
from PySide6.QtQuickWidgets import QQuickWidget
from PySide6.QtQuick3D import QQuick3DGeometry,QQuick3DTextureData
from marine_sat_sim.application.scene import scene_snapshot,P
from marine_sat_sim.application.visual_geometry import (OceanSurface,rail_mesh,bevelled_box,
    reflector_rim,tube_mesh,split_hull_regions,waterline_boot_mesh,contact_system_vessel,visual_speed_xy,
    ocean_parameter_link,production_hull,production_dish,wake_layers_ned,wake_layer_colors,resolved_sky_path,
    smooth_vertex_normals,visual_sea_detail,ocean_uv,VISUAL_WAKE_CLASSIFICATION,hull_region_colors,
    drape_visual_wake,stern_source_foam,rubbing_strake_mesh,bridge_windows_mesh,survey_fittings_mesh)
from marine_sat_sim.application.visual_antenna import (
    radome_v2_mesh, circular_deck_mesh, az_column_mesh, feed_assembly_v2, el_yoke_mesh,
    cable_loops_mesh, electronics_boxes_mesh, bolt_ring_mesh, az_drive_mesh,
    az_turntable_mesh, reflector_rear_mesh, dish_support_arm, heatsink_mesh, EL_PIVOT_Y, DISH_OFFSET,
    DISH_RADIUS, DISH_FOCAL)
from marine_sat_sim.application.visual_catalog import visual_fallback_active
from marine_sat_sim.application.presentation import DISPLAY_DEFAULTS

# Vessel motion comes from the synthetic 6DOF oscillator fixture in every executable scenario
# (hydrodynamics/fixture.py): its amplitudes are not those of a hull. Said once in the HUD.
VESSEL_MOTION_LABEL='VESSEL MOTION: SYNTHETIC OSCILLATOR FIXTURE — amplitudes not physical'
WAKE_TURN_LABEL='WAKE HIDDEN DURING TURN (no track model)'


def sprite_cache_dir():
    """Writable per-user cache for generated sprites (never the package directory, which may be
    read-only: site-packages, network share). QStandardPaths CacheLocation, else the system temp."""
    import tempfile
    base=''
    try:
        from PySide6.QtCore import QStandardPaths
        base=QStandardPaths.writableLocation(QStandardPaths.StandardLocation.CacheLocation) or ''
    except Exception:
        base=''
    root=Path(base) if base else Path(tempfile.gettempdir())
    return root/'marinesat'/'sprites'


def generated_sprite(writer,name):
    """Write a generated sprite into the cache dir; fall back to a shipped copy next to the
    package when the cache is unwritable; '' when neither exists (the QML particle then has no
    sprite texture — a visual degradation, never a start-up failure)."""
    shipped=Path(__file__).with_name('assets')/name
    try:
        return QUrl.fromLocalFile(str(writer(sprite_cache_dir()/name))).toString()
    except Exception:
        return QUrl.fromLocalFile(str(shipped)).toString() if shipped.is_file() else ''


class Geometry(QQuick3DGeometry):
    def __init__(self,vertices,indices=None,lines=False,colors=False,texcoords=False):
        super().__init__(); self.lines=lines; self.indices=None;self.colors=colors;self.texcoords=texcoords;self.buffer=None
        self.setStride(12 if lines else 60 if colors else 32 if texcoords else 24)
        self.addAttribute(QQuick3DGeometry.Attribute.Semantic.PositionSemantic,0,QQuick3DGeometry.Attribute.ComponentType.F32Type)
        if not lines:self.addAttribute(QQuick3DGeometry.Attribute.Semantic.NormalSemantic,12,QQuick3DGeometry.Attribute.ComponentType.F32Type)
        if getattr(self,'texcoords',False):
            self.addAttribute(QQuick3DGeometry.Attribute.Semantic.TexCoord0Semantic,24,QQuick3DGeometry.Attribute.ComponentType.F32Type)
        if colors:
            self.addAttribute(QQuick3DGeometry.Attribute.Semantic.ColorSemantic,24,QQuick3DGeometry.Attribute.ComponentType.F32Type)
            self.addAttribute(QQuick3DGeometry.Attribute.Semantic.TexCoordSemantic,40,QQuick3DGeometry.Attribute.ComponentType.F32Type)
            self.addAttribute(QQuick3DGeometry.Attribute.Semantic.TangentSemantic,48,QQuick3DGeometry.Attribute.ComponentType.F32Type)
        self.setPrimitiveType(QQuick3DGeometry.PrimitiveType.Lines if lines else QQuick3DGeometry.PrimitiveType.Triangles)
        if indices is not None:
            self.indices=np.asarray(indices,dtype=np.uint32).reshape(-1,3)
            self.setIndexData(QByteArray(self.indices.tobytes()))
            self.addAttribute(QQuick3DGeometry.Attribute.Semantic.IndexSemantic,0,QQuick3DGeometry.Attribute.ComponentType.U32Type)
        self.assign(vertices)
    def assign(self,vertices,indices=None,normals=None,colors=None,bounds=None):
        vertices=np.asarray(vertices,dtype=np.float32)
        if self.lines:buffer=vertices
        else:
            if normals is None:
                normals=np.zeros_like(vertices);faces=self.indices
                cross=np.cross(vertices[faces[:,1]]-vertices[faces[:,0]],vertices[faces[:,2]]-vertices[faces[:,0]])
                for j in range(3):np.add.at(normals,faces[:,j],cross)
                lengths=np.linalg.norm(normals,axis=1);normals/=np.maximum(lengths[:,None],1e-12)
            shape=(len(vertices),15 if self.colors else 8 if self.texcoords else 6)
            if self.buffer is None or self.buffer.shape!=shape:self.buffer=np.empty(shape,dtype=np.float32)
            buffer=self.buffer;buffer[:,:3]=vertices;buffer[:,3:6]=normals
            if self.texcoords and colors is not None:
                buffer[:,6:8]=colors
            if self.colors:
                buffer[:,6:10]=colors if colors is not None else 1.
                buffer[:,10:12]=ocean_uv(vertices)
                tangent=np.c_[np.ones(len(vertices)),-normals[:,0]/np.maximum(normals[:,1],1e-6),np.zeros(len(vertices))]
                tangent/=np.maximum(np.linalg.norm(tangent,axis=1)[:,None],1e-9);buffer[:,12:15]=tangent
        self.setVertexData(QByteArray(buffer.tobytes()))
        lo,hi=bounds if bounds is not None else (vertices.min(axis=0),vertices.max(axis=0))
        self.setBounds(QVector3D(*lo),QVector3D(*hi)); self.update()


def grid_indices(size):
    return [(r*size+c,(r+1)*size+c,r*size+c+1,(r+1)*size+c,(r+1)*size+c+1,r*size+c+1)
        for r in range(size-1) for c in range(size-1)]


# Bridge keys QML reads that change only on an operator action or a new run / sea state (camera, display
# options, labels, ids, slot markers, sea-state uniforms ...). They are published through SceneBridge.statics,
# re-sent ONLY when their content changes, so the QML bindings that read them (root.s.<key>) are not
# re-evaluated on every presented frame. Every other key stays in SceneBridge.frame (root.f.<key>), emitted
# with every frame. Python keeps ONE dict (bridge.value): every caller still updates it and emits `changed`.
# Correctness never depends on this list (static content is compared on every emit); a key placed here that
# does change per frame only costs a statics emission. QML must read these keys via root.s / statics only
# (guarded by tests/test_phase2_pacing_layout.py).
STATIC_FRAME_KEYS=frozenset((
    'camera','selected_component','overlays','legacy_procedural','use_real_vessel','radome_visible','quality',
    'preview','component_ids','has_waves','course_target_deg','maneuver_type','hud_mode','show_hud','foam','shadows',
    'wind_heading','wind_speed_m_s','wind_from_deg','wind_known','wind_rotor_rpm','wind_instrument','wind_direction',
    'wave_heading','wave_direction','airflow_visible','mount','mount_visible','installation_active','service_mode',
    'world_axes','body_axes','pedestal_axes','satellite_marker','target_visible','boresight_visible','tracking_visible',
    'inspection_view','slot_markers','sky_available','visual_draft_offset_m','focus_serial','focus_position',
    'ocean_gpu','ocean_foam','ocean_hs','ocean_heading','ocean_recordedCount','ocean_detailCount','ocean_shortCount',
    'ocean_normalStrength','ocean_foamThreshold','ocean_streakLevel'))


def _same_content(a,b):
    try:
        return bool(a==b)
    except Exception:            # e.g. an ndarray value: treat as changed (never suppress an update)
        return False


class SceneBridge(QObject):
    changed=Signal()
    frameChanged=Signal()        # dynamic map: every emit of `changed`
    staticsChanged=Signal()      # static map: only when its content changed
    selected=Signal(str)
    slot_selected=Signal(str)
    fit_requested=Signal()
    @Slot(str)
    def choose(self,identity):self.selected.emit(identity)
    @Slot(str)
    def chooseSlot(self,identity):self.slot_selected.emit(identity)
    @Slot()
    def fitView(self):self.fit_requested.emit()
    def __init__(self):
        super().__init__(); self.value={'position':[0,0,0],'vessel_rotation':[1,0,0,0],
            'az_rotation':[1,0,0,0],'el_rotation':[1,0,0,0],'mount':[0,5,0],
            'camera':'Perspective','overlays':True,'has_waves':False,'hud':'Awaiting simulation truth · RF NOT IMPLEMENTED',
            'quality':'MEDIUM','show_hud':True,'world_axes':False,'body_axes':False,'pedestal_axes':False,
            'boresight_visible':True,'target_visible':True,'wave_direction':False,'wind_direction':False,
            'mount_visible':False,'shadows':True,'foam':True,'sea':'Recorded sea state unavailable','target_hud':'GEO · NOT TO ORBITAL SCALE',
            'wave_heading':0.,'wind_heading':0.,'wind_known':False,'mode':'READY',
            'component_nodes':[],'component_ids':{},'selected_component':'','slot_markers':[],'component_labels':False,
            'sky_available':resolved_sky_path().is_file(),
            'visual_fallback_active':visual_fallback_active(),
            'radome_visible':True,'satellite_marker':True,'visual_draft_offset_m':0.,
            'environment':'DAY_CLEAR','los_marker':[0,5,8],'wake_visible':True,
            'physical_ocean':'—','visual_ocean':'—','synchronization':'PARAMETER_LINKED',
            'vessel_visual':'visual.vessel.research-loft-17m · NOT S175 · != VesselDefinition',
            'antenna_visual':'procedural maritime radome/gimbal · NOT OEM CAD',
            'physical_vessel':'SYNTHETIC oscillator fixture; not a hull',
            'hydro_model':'SYNTHETIC exponential oscillators',
            'acquired_vessel':False,'acquired_dish':False,
            'visual_waterline_y':0.,'boot_stripe_band':0.38,'visual_illustrated_speed_m_s':0.,
            'wake_classification':VISUAL_WAKE_CLASSIFICATION,'wake_gate':0.,
            'render_backend':'qt_quick_3d','particle_foam':True,
            'use_real_vessel':False,'legacy_procedural':False,'vessel_mesh_ok':False,
            'watch_status':'FAIL','identity_banner':'VISUAL VESSEL:\n—\nHYDRODYNAMIC MODEL:\n—\nGEOMETRY MATCH:\nNOT MATCHED'}
        self._dynamic={};self._statics={};self._statics_seen=None;self.static_emits=0;self.frame_emits=0
        self.changed.connect(self._publish)
        self._publish()
    def _publish(self):
        """Split bridge.value into the dynamic map (always re-sent) and the static map (re-sent only when
        its content differs from the last one sent). Statics are announced first, so a frame handler
        (onFChanged) always sees the current camera / options."""
        value=self.value
        statics={k:v for k,v in value.items() if k in STATIC_FRAME_KEYS}
        self._dynamic={k:v for k,v in value.items() if k not in STATIC_FRAME_KEYS}
        if self._statics_seen is None or not _same_content(statics,self._statics_seen):
            import copy
            try:seen=copy.deepcopy(statics)
            except Exception:seen=None          # not copyable: compare nothing, resend next time (never stale)
            self._statics=statics;self._statics_seen=seen;self.static_emits+=1
            self.staticsChanged.emit()
        self.frame_emits+=1
        self.frameChanged.emit()
    @Property('QVariantMap',notify=frameChanged)
    def frame(self): return self._dynamic
    @Property('QVariantMap',notify=staticsChanged)
    def statics(self): return self._statics


_SEA_CACHE={}


def wind_fields(speed_m_s,toward_rad):
    """TRUE WIND presentation fields from the scenario's steady wind (toward convention)."""
    from marine_sat_sim.visualization.wind_instrument import wind_from_deg,rotor_rpm
    speed=float(speed_m_s or 0.);toward=float(toward_rad)
    return dict(wind_speed_m_s=speed,wind_heading=float(np.rad2deg(toward)),wind_known=True,
                wind_from_deg=wind_from_deg(toward),wind_rotor_rpm=rotor_rpm(speed),
                wind_source='TRUE WIND · steady scenario input (no apparent wind recorded; vessel speed 0)')


class Viewport(QQuickWidget):
    component_selected=Signal(str)
    slot_selected=Signal(str)
    def __init__(self):
        super().__init__(); self.bridge=SceneBridge(); self.components=None; self.last_wave=-1.; self.frame_updates=0
        from marine_sat_sim.visualization.propeller_visual import PropellerVisualClock
        self.propeller_clock=PropellerVisualClock(); self.propeller_parts=[]
        self.bridge.value.update(self.propeller_clock.frame_fields())
        self.assembly=None;self.component_types={};self.last_component_row=None
        self.bridge.selected.connect(self.component_selected);self.bridge.slot_selected.connect(self.slot_selected)
        self.bridge.fit_requested.connect(self.fit_vessel);self.orbit=None
        self.setResizeMode(QQuickWidget.ResizeMode.SizeRootObjectToView)
        self.surface=OceanSurface(dense=True)
        self.ocean=Geometry(self.surface.vertices,self.surface.indices,colors=True)
        # OCEAN LIFE (presentation only): representative fish under the visual surface; never a model input.
        from marine_sat_sim.visualization.ocean_life import fish_mesh
        fv,fi=fish_mesh();self.fish_geometry=Geometry(fv,fi);self.life=None;self.life_key=None
        # Optical microstructure only: it never changes surface heights,
        # recorded components, sensor signals, loads or numerical state.
        # GPU sea: the same closed-form visual sea is evaluated in the vertex shader from a
        # small float texture, so no per-frame Python mesh work (visualization/gpu_ocean.py).
        import os
        self.gpu_ocean=os.environ.get('MARINESAT_CPU_OCEAN')!='1'
        self.ocean_waves=QQuick3DTextureData();self.ocean_waves.setFormat(QQuick3DTextureData.Format.RGBA32F)
        self.ocean_waves.setSize(QSize(128,3));self.ocean_waves.setTextureData(QByteArray(np.zeros((3,128,4),np.float32).tobytes()))
        self._ocean_key=None;self._ocean_static=None;self.ocean_uniforms=dict(recordedCount=0.,detailCount=0.,heading=0.,hs=0.)
        self.water_normal=QQuick3DTextureData()
        ntex=512
        rng=np.random.default_rng(17)
        # Periodic isotropic optical spectrum avoids the old 35 coherent sine
        # stripes and discontinuous noninteger-frequency texture seams.
        freq=np.fft.fftfreq(ntex)*ntex
        kx,ky=np.meshgrid(freq,freq);kr=np.hypot(kx,ky)
        spectrum=np.zeros_like(kr)
        for center,width,weight in ((7.,4.,1.),(25.,12.,.30),(78.,28.,.07)):
            spectrum+=weight*np.exp(-.5*((kr-center)/width)**2)
        spectrum[0,0]=0.
        field=np.fft.fft2(rng.normal(size=(ntex,ntex)))*spectrum
        nx=np.fft.ifft2(1j*kx*field).real
        ny=np.fft.ifft2(1j*ky*field).real
        scale=.20/max(float(np.sqrt(np.mean(nx*nx+ny*ny))),1e-9)
        nx*=scale;ny*=scale
        normal=np.stack([nx,ny,np.ones_like(nx)],axis=-1);normal/=np.linalg.norm(normal,axis=-1,keepdims=True)
        rgba=np.concatenate([((normal*.5+.5)*255).astype(np.uint8),np.full((ntex,ntex,1),255,np.uint8)],axis=-1)
        self.water_normal.setSize(QSize(ntex,ntex));self.water_normal.setFormat(QQuick3DTextureData.Format.RGBA8)
        self.water_normal.setTextureData(QByteArray(rgba.tobytes()))
        grid=[]
        for d in range(-35,36,5): grid += [[d,0,-35],[d,0,35],[-35,0,d],[35,0,d]]
        self.grid=Geometry(grid,lines=True)
        hull=production_hull()
        vertices,triangles=hull['vertices'],hull['indices']
        full_normals=smooth_vertex_normals(vertices,triangles)
        above,below,boot=split_hull_regions(vertices,triangles,boot_half=0.13)
        paint=hull_region_colors(vertices)
        self.hull=Geometry(vertices,triangles);self.hull.assign(vertices,normals=full_normals)
        self.hull_under=Geometry(vertices,below);self.hull_under.assign(vertices,normals=full_normals)
        self.hull_boot=Geometry(vertices,boot);self.hull_boot.assign(vertices,normals=full_normals)
        self.hull_top=Geometry(vertices,triangles,colors=True)
        self.hull_top.assign(vertices,normals=full_normals,colors=paint)
        if hull['acquired']:
            dummy_deck=np.array([[0.,1.2,0.],[.01,1.2,0.],[0.,1.2,.01]],np.float32)
            self.deck=Geometry(dummy_deck,[0,1,2])
        else:
            self.deck=Geometry(hull['deck'],hull['deck_indices'])
        self.rails=Geometry(*tube_mesh(rail_mesh()))
        self.boot=Geometry(*waterline_boot_mesh())
        fv,fi,_=contact_system_vessel(0.)
        self.foam_ribbon=Geometry(fv,fi)
        dummy={'vessel_surge_m':0.,'vessel_sway_m':0.,'vessel_heave_m':0.,
               'vessel_roll_rad':0.,'vessel_pitch_rad':0.,'vessel_yaw_rad':0.}
        (wv,wi),(cv,ci)=wake_layers_ned(dummy,.4,'MEDIUM')
        wc,cc=wake_layer_colors(dummy,.4,'MEDIUM')
        self.wake=Geometry((P@np.asarray(wv).T).T,wi,colors=True)
        self.wake.assign((P@np.asarray(wv).T).T,colors=wc)
        self.wake_core=Geometry((P@np.asarray(cv).T).T,ci,colors=True)
        self.wake_core.assign((P@np.asarray(cv).T).T,colors=cc)
        dish=production_dish()
        self.dish=Geometry(dish['vertices'],dish['indices'])
        self.rim=Geometry(*reflector_rim(radius=DISH_RADIUS,focal_length=DISH_FOCAL))
        self.house=Geometry(*bevelled_box(6.4,1.7,3.5,.20))
        self.bridge_mesh=Geometry(*bevelled_box(3.4,1.05,3.0,.14))
        self.windows=Geometry(*bridge_windows_mesh())
        self.strake=Geometry(*rubbing_strake_mesh())
        self.fittings=Geometry(*survey_fittings_mesh())
        self.motor_mesh=Geometry(*bevelled_box(100,88,88,9));self.sensor_mesh=Geometry(*bevelled_box(65,42,60,7))
        fv,fi=feed_assembly_v2();self.feed=Geometry(fv,fi)
        rv,ri=radome_v2_mesh();self.radome=Geometry(rv,ri)
        dv,di=circular_deck_mesh();self.antenna_deck=Geometry(dv,di)
        cv,ci=az_column_mesh();self.az_column=Geometry(cv,ci)
        yv,yi=el_yoke_mesh();self.el_yoke=Geometry(yv,yi)
        kv,ki=cable_loops_mesh();self.cables=Geometry(kv,ki)
        ev,ei=electronics_boxes_mesh();self.eboxes=Geometry(ev,ei)
        bv,bi=bolt_ring_mesh();self.bolts=Geometry(bv,bi)
        tv,ti=az_turntable_mesh();self.az_table=Geometry(tv,ti)
        dvv,dii=az_drive_mesh();self.az_drive=Geometry(dvv,dii)
        rvv,rii=reflector_rear_mesh();self.dish_rear=Geometry(rvv,rii)
        av,ai=dish_support_arm();self.dish_arm=Geometry(av,ai)
        hv,hi=heatsink_mesh();self.heatsink=Geometry(hv,hi)
        sv,si,sc=stern_source_foam(0.)
        self.stern_foam=Geometry(sv,si,colors=True);        self.stern_foam.assign(sv,colors=sc)
        from marine_sat_sim.visualization.antenna_platform import platform_mesh
        from marine_sat_sim.visualization.visual_bulwark import bulwark_mesh
        self.visual_bulwark=Geometry(*bulwark_mesh())
        self.antenna_platform=Geometry(*platform_mesh())
        self.target=Geometry([[0,5,0],[8,9,0]],lines=True); self.bore=Geometry([[0,5,0],[8,8,0]],lines=True)
        self.bridge.value.update(acquired_vessel=bool(hull['acquired']),acquired_dish=bool(dish['acquired']),
            sky_available=resolved_sky_path().is_file(),visual_fallback_active=visual_fallback_active())
        context=self.rootContext()
        from marine_sat_sim.visualization.engineering_bench import hardware,structure,ORIGINS,QT,SCALE
        from marine_sat_sim.visualization.antenna_geometry import MATERIALS,ROTATING_GROUPS,PIVOT_Z
        self.engineering_meshes=[];component_meshes={};structural=[]
        def uploaded(vertices,triangles,normals):
            mesh=Geometry(vertices,triangles);mesh.assign(vertices,normals=normals)
            self.engineering_meshes.append(mesh);return mesh
        for role in ORIGINS:
            component_meshes[role]={material:uploaded(*data) for material,data in hardware(role).items()}
        assembly=structure()
        el_groups={'DISH_BACK_STRUCTURE','PARABOLIC_REFLECTOR','FEED_SUPPORT','FEED_HORN','RF_ELECTRONICS'}
        for (group,material),mesh in assembly.meshes.items():
            vertices=np.asarray(mesh.vertices)@QT.T*SCALE;normals=np.asarray(mesh.normals)@QT.T
            color,metal,rough,*_=MATERIALS[material]
            structural.append(dict(geometry=uploaded(vertices,mesh.triangles,normals),
                color='#'+''.join(f'{int(v*255):02x}' for v in color),metal=metal,rough=rough,
                stage='EL' if group in el_groups else 'AZ' if group in ROTATING_GROUPS else 'BASE',
                # Static looms are fixed structure; replaceable leads are generated below.
                radome=group=='RADOME',cable=False))
        # Generated AZ gearbox adapter ring (fixed AZ-stage structure): its bore follows the installed gearbox
        # top flange so every gearbox variant is face-seated (red-team I4). Same topology for every variant,
        # so later changes only reassign vertices (_update_attachments).
        from marine_sat_sim.visualization.antenna_geometry import gearbox_adapter_mesh
        adapter=gearbox_adapter_mesh(None);color,metal,rough,*_=MATERIALS['Stainless']
        self.gearbox_adapter=uploaded(np.asarray(adapter.vertices)@QT.T*SCALE,adapter.triangles,np.asarray(adapter.normals)@QT.T)
        self._gearbox_adapter_scale=None
        structural.append(dict(geometry=self.gearbox_adapter,color='#'+''.join(f'{int(v*255):02x}' for v in color),metal=metal,rough=rough,
                               stage='AZ',radome=False,cable=False))
        context.setContextProperty('engineeringComponents',component_meshes)
        context.setContextProperty('engineeringStructure',structural)
        context.setContextProperty('engineeringElevationPivot',PIVOT_Z*SCALE)
        from marine_sat_sim.visualization.engineering_bench import fastener_mesh
        bolt=fastener_mesh();context.setContextProperty('serviceBoltMesh',uploaded(bolt.vertices,bolt.triangles,bolt.normals))
        self._setup_attachments(context)
        context.setContextProperty('waterNormalTexture',self.water_normal)
        context.setContextProperty('oceanWaveTexture',self.ocean_waves)
        from marine_sat_sim.visualization.wind_instrument import instrument_parts
        parts=instrument_parts();self.wind_parts=parts;self.wind_meshes={}
        for key in ('anemometer_static','anemometer_rotor','anemometer_disc','vane_static','vane_rotor','anemometer_cable','vane_cable'):
            v,n,i=parts[key];g=Geometry(np.asarray(v,np.float32),np.asarray(i,np.uint32));g.assign(np.asarray(v,np.float32),normals=np.asarray(n,np.float32));self.wind_meshes[key]=g
        context.setContextProperty('windMeshes',self.wind_meshes)
        # Hierarchy: vessel -> yardarm mount (MAST_MOUNT, fitted to the mast mesh) -> sensor body -> rotor / vane.
        context.setContextProperty('windInstrumentInfo',dict(anemometer_mount=list(parts['anemometer_mount']),vane_mount=list(parts['vane_mount']),
            hub=float(parts['rotor_hub_height']),pivot=float(parts['vane_pivot_height']),arm_radius=float(parts['arm_radius']),
            classification=parts['classification']))
        context.setContextProperty('skySource',QUrl.fromLocalFile(str(resolved_sky_path())).toString())
        for name,value in [('sceneBridge',self.bridge),('oceanMesh',self.ocean),('fishMesh',self.fish_geometry),('gridMesh',self.grid),('hullMesh',self.hull),('hullTopMesh',self.hull_top),('hullUnderMesh',self.hull_under),('hullBootMesh',self.hull_boot),('deckMesh',self.deck),('railMesh',self.rails),('bootMesh',self.boot),('foamMesh',self.foam_ribbon),('wakeMesh',self.wake),('wakeCoreMesh',self.wake_core),('feedMesh',self.feed),('dishMesh',self.dish),('targetMesh',self.target),('boreMesh',self.bore)]: context.setContextProperty(name,value)
        for name,value in [('rimMesh',self.rim),('houseMesh',self.house),('bridgeMesh',self.bridge_mesh),
                            ('radomeMesh',self.radome),('antennaDeckMesh',self.antenna_deck),
                            ('azColumnMesh',self.az_column),('elYokeMesh',self.el_yoke),
                            ('cableMesh',self.cables),('eboxMesh',self.eboxes),('boltMesh',self.bolts),
                            ('azTableMesh',self.az_table),('azDriveMesh',self.az_drive),
                            ('dishRearMesh',self.dish_rear),('dishArmMesh',self.dish_arm),
                            ('heatsinkMesh',self.heatsink),
                            ('windowMesh',self.windows),
                            ('strakeMesh',self.strake),('fittingsMesh',self.fittings),
                            ('sternFoamMesh',self.stern_foam),
                            ('visualBulwarkMesh',self.visual_bulwark),
                            ('antennaPlatformMesh',self.antenna_platform)]:context.setContextProperty(name,value)
        context.setContextProperty('motorHousingMesh',self.motor_mesh);context.setContextProperty('sensorHousingMesh',self.sensor_mesh)
        self.visual_vessel_id='visual.vessel.research-vessel-ii'
        self.vessel_mesh_ok=False
        self.vessel_parts=[]
        self._white_texture=Path(__file__).with_name('assets')/'white_pixel.png'
        if not self._white_texture.exists():
            from PySide6.QtGui import QImage
            image=QImage(1,1,QImage.Format.Format_RGB32); image.fill(0xffffffff); image.save(str(self._white_texture))
        try:
            from PySide6.QtCore import QObject, Property
            from marine_sat_sim.visualization.research_vessel_mesh import load_material_groups, texture_dir
            from marine_sat_sim.visualization.propeller_visual import MESH_GROUP, extract_propeller_meshes
            loaded=load_material_groups()
            folder=texture_dir()
            parts=[]
            class VesselPart(QObject):
                def __init__(self, geometry, url, tint):
                    super().__init__(); self._geometry=geometry; self._url=url; self._tint=tint
                @Property(QObject, constant=True)
                def geometry(self): return self._geometry
                @Property(str, constant=True)
                def textureUrl(self): return self._url
                @Property('QVariantList', constant=True)
                def tint(self): return self._tint
            class PropellerPart(QObject):
                def __init__(self, geometry, url, tint, pivot, axis):
                    super().__init__()
                    self._geometry=geometry; self._url=url; self._tint=tint
                    self._pivot=[float(v) for v in pivot]; self._axis=[float(v) for v in axis]
                @Property(QObject, constant=True)
                def geometry(self): return self._geometry
                @Property(str, constant=True)
                def textureUrl(self): return self._url
                @Property('QVariantList', constant=True)
                def tint(self): return self._tint
                @Property('QVariantList', constant=True)
                def pivot(self): return self._pivot
                @Property('QVariantList', constant=True)
                def axis(self): return self._axis
            propeller_meshes=extract_propeller_meshes(loaded)
            spinning={MESH_GROUP} if propeller_meshes else set()
            for group in loaded['groups']:
                if group['name'] in spinning:
                    continue
                start=group['start']; count=group['count']
                tri=loaded['triangles']
                chosen=tri[(tri[:,0]>=start)&(tri[:,0]<start+count)]-start
                geometry=Geometry(loaded['positions'][start:start+count], chosen, texcoords=True)
                geometry.assign(loaded['positions'][start:start+count], normals=loaded['normals'][start:start+count], colors=loaded['uvs'][start:start+count])
                texture=folder/group['texture'] if group['texture'] else self._white_texture
                tint=[1,1,1] if group['texture'] else list(group['kd'])
                parts.append(VesselPart(geometry, QUrl.fromLocalFile(str(texture)).toString(), tint))
            prop_parts=[]
            for mesh in propeller_meshes:
                texture=folder/mesh['texture'] if mesh['texture'] else self._white_texture
                tint=[1,1,1] if mesh['texture'] else list(mesh['kd'])
                geometry=Geometry(mesh['local_positions'], mesh['triangles'], texcoords=True)
                geometry.assign(mesh['local_positions'], normals=mesh['normals'], colors=mesh['uvs'])
                prop_parts.append(PropellerPart(geometry, QUrl.fromLocalFile(str(texture)).toString(), tint, mesh['pivot'], mesh['axis']))
            self.propeller_parts=prop_parts
            self.vessel_parts=parts
            self.vessel_mesh_ok=bool(parts)
            self.bridge.value['camera']='FOLLOW'
            self.bridge.value['hud_mode']='ENGINEERING'
            self.set_camera('FOLLOW')
            self.bridge.value['radome_visible']=False
            self.bridge.value['satellite_marker']=False
            self.bridge.value['target_visible']=False
            self.bridge.value['boresight_visible']=False
            self.bridge.value['overlays']=False
        except Exception as exc:
            from marine_sat_sim.gui.errors import application_log
            from marine_sat_sim.visualization.research_vessel_mesh import LEGACY_ID, SOURCE_ZIP, repository_root
            self.vessel_mesh_ok=False
            if not (repository_root()/SOURCE_ZIP).is_file():
                application_log().info('Research Vessel II is not distributed; the generic procedural hull is shown (%s)',exc)
                self.visual_vessel_id=LEGACY_ID
                self.bridge.value['use_real_vessel']=False
                self.bridge.value['legacy_procedural']=True
                self.bridge.value['watch_status']='LEGACY'
                self.bridge.value['identity_banner']='VISUAL VESSEL:\nLEGACY PROCEDURAL VISUAL\nHYDRODYNAMIC MODEL:\nSynthetic 6DOF oscillator fixture — not this hull\nGEOMETRY MATCH:\nNOT MATCHED'
            else:
                application_log().warning('Research Vessel II could not be loaded (%s: %s)',type(exc).__name__,exc)
                self.bridge.value['watch_status']='FAIL'
                self.bridge.value['identity_banner']='VISUAL VESSEL:\nMESH MISSING\nHYDRODYNAMIC MODEL:\nSynthetic 6DOF oscillator fixture — not this hull\nGEOMETRY MATCH:\nNOT MATCHED\n'+str(exc)
        context.setContextProperty('vesselMaterialGroups', self.vessel_parts)
        context.setContextProperty('propellerGroups', self.propeller_parts)
        # Generated spray sprite -> user cache dir (A2-06). The former 'foamSource' write was dead:
        # scene.qml never referenced it (only 'spraySource' is bound).
        from marine_sat_sim.application.visual_mesh import write_spray_sprite
        context.setContextProperty('spraySource',generated_sprite(write_spray_sprite,'spray_droplet.png'))
        self.setSource(QUrl.fromLocalFile(str(Path(__file__).with_name('scene.qml'))))
    def _setup_attachments(self,context):
        """Connector-driven leads: fixed topology GPU buffers, vertices follow anchors."""
        from marine_sat_sim.visualization import attachments as at
        class Lead(QObject):
            def __init__(self,role,stage,cable,plug):
                super().__init__();self._role=role;self._stage=stage;self._cable=cable;self._plug=plug
            @Property(str,constant=True)
            def role(self):return self._role
            @Property(str,constant=True)
            def stage(self):return self._stage
            @Property(QObject,constant=True)
            def cable(self):return self._cable
            @Property(QObject,constant=True)
            def plug(self):return self._plug
        self.attachment_leads={};self._lead_objects=[];self._attachment_key=None;self.attachment_cables={}
        tube=at.tube_indices(at.CABLE_SAMPLES);plug=at.plug_indices()
        for role,route in at.ROUTES.items():
            path=np.zeros((at.CABLE_SAMPLES,3));path[:,0]=np.linspace(0,1e-3,at.CABLE_SAMPLES)
            v,n=at.tube_vertices(path,route['radius']);v,n=v@at.QT.T*at.SCALE,n@at.QT.T;cable=Geometry(v,tube);cable.assign(v,normals=n)
            v,n=at.plug_vertices((0,0,0),(1,0,0),route['plug']);v,n=v@at.QT.T*at.SCALE,n@at.QT.T;plugmesh=Geometry(v,plug);plugmesh.assign(v,normals=n)
            lead=Lead(role,route['stage'],cable,plugmesh);self.attachment_leads[role]=lead;self._lead_objects.append(lead)
        context.setContextProperty('attachmentLeads',self._lead_objects)
    def _update_attachments(self,nodes):
        from marine_sat_sim.visualization import attachments as at
        from marine_sat_sim.visualization.engineering_bench import QT,SCALE
        sequence=getattr(self,'service_sequence',None);frame=sequence.frame() if sequence else None
        self._update_gearbox_adapter(nodes)
        cables=at.cable_states(nodes,frame,getattr(self,'service_mode','NORMAL'),sequence.role if sequence else None,getattr(self,'service_candidate',None))
        key=tuple((r,c['state'],tuple(np.round(c['plug_tip'],6))) for r,c in sorted(cables.items()))
        self.attachment_cables=cables
        summary={r:dict(state=c['state'],mated=c['mated'],route=c['route']) for r,c in cables.items()}
        for role in self.attachment_leads:summary.setdefault(role,dict(state='ABSENT',mated=False,route=''))
        if key==self._attachment_key:return summary
        self._attachment_key=key
        for role,c in cables.items():
            lead=self.attachment_leads[role]
            v,n=at.tube_vertices(c['path'],c['radius']);lead._cable.assign(v@QT.T*SCALE,normals=n@QT.T)
            v,n=at.plug_vertices(c['plug_tip'],c['plug_direction'],c['plug_radius']);lead._plug.assign(v@QT.T*SCALE,normals=n@QT.T)
        return summary
    def _update_gearbox_adapter(self,nodes):
        """Resize the fixed adapter ring to the SEATED gearbox (presentation only). While a gearbox is being
        extracted/inserted (non-zero service offset) the ring keeps the last seated size."""
        mesh=getattr(self,'gearbox_adapter',None)
        if mesh is None:return
        from marine_sat_sim.visualization import attachments as at
        from marine_sat_sim.visualization.engineering_bench import QT,SCALE
        from marine_sat_sim.visualization.antenna_geometry import gearbox_adapter_mesh
        node=next((n for n in nodes or [] if n.get('kind')=='gearbox'),None)
        if node is None or np.linalg.norm(np.asarray(node.get('service_delta_local',(0.,0.,0.)),float))>1e-6:return
        scale=tuple(np.round(at.scale_of(node),5))
        if scale==self._gearbox_adapter_scale:return
        self._gearbox_adapter_scale=scale;m=gearbox_adapter_mesh(np.asarray(scale))
        mesh.assign(np.asarray(m.vertices)@QT.T*SCALE,normals=np.asarray(m.normals)@QT.T)
    def _orbit(self):
        if self.orbit is None:
            from marine_sat_sim.visualization.watch import OrbitAuthority
            self.orbit=OrbitAuthority()
        return self.orbit
    def _pose_for_orbit(self,row):
        from marine_sat_sim.visualization.visual_asset import qt_pose
        if row is None:
            return {'position':[0.0,0.0,0.0],'vessel_rotation':[1.0,0.0,0.0,0.0]},[0.0,0.0,0.0]
        pose=qt_pose({'vessel':{'pose':{
            'position_ned_m':[float(row['vessel_surge_m']),float(row['vessel_sway_m']),float(row['vessel_heave_m'])],
            'orientation_rad':[float(row['vessel_roll_rad']),float(row['vessel_pitch_rad']),float(row['vessel_yaw_rad'])]}},
            'antenna':{'azimuth_rad':float(row.get('antenna_azimuth_rad',0.0)),'elevation_rad':float(row.get('antenna_elevation_rad',0.0))}})
        from marine_sat_sim.visualization.research_vessel_mesh import mount_local_m
        return pose,list(mount_local_m())
    def set_camera(self,name):
        if name in ('WIND INSTRUMENT','SEA LEVEL'):
            first,_,rest=str(self.bridge.value.get('hud_text','')).partition('\n')
            for word in ('FOLLOW','FREE','BOW','STERN','ANTENNA TRACKING','ANTENNA','ENGINEERING','TRACKING','WIND INSTRUMENT','SEA LEVEL','COMPONENT'):
                if '   '+word+'   ' in first+'   ':first=(first+'   ').replace('   '+word+'   ','   '+name+'   ',1).rstrip();break
            self.bridge.value.update(camera=name,hud_text=first+('\n'+rest if rest else ''));self.bridge.changed.emit();return
        if name in ('TRACKING','ANTENNA TRACKING'):
            self.bridge.value.update(camera=name,overlays=True,target_visible=True,boresight_visible=True,satellite_marker=True,tracking_visible=True)
            if name=='ANTENNA TRACKING':self.bridge.value['radome_visible']=False  # the stabilized dish must be visible
            self.bridge.changed.emit()
            return
        if name=='Selected Component':
            self.focus_selected()
            return
        from marine_sat_sim.visualization.visual_asset import research_vessel_descriptor
        from marine_sat_sim.visualization.watch import normalize_camera
        name=normalize_camera(name)
        self.bridge.value['camera']=name
        row=getattr(self,'last_component_row',None)
        if row is None:
            self.publish_startup_rest(camera=name)
            return
        pose,mount=self._pose_for_orbit(row)
        if getattr(self,'_watch_descriptor',None) is None:
            self._watch_descriptor=research_vessel_descriptor()
        anchors={item.id:item.position_m for item in self._watch_descriptor.anchors}
        self._orbit().select(name,pose['position'],pose['vessel_rotation'],mount,anchors)
        self.present(row,getattr(self,'preview_components',None))
    def fit_vessel(self):
        self.set_camera('ENGINEERING')
    def focus_selected(self):
        key=self.bridge.value['selected_component']
        node=next((n for n in self.bridge.value['component_nodes'] if n['instanceId']==key),None)
        if node:
            self.bridge.value['radome_visible']=False
        self.bridge.value['focus_position']=node['position'] if node else [0,5,0]
        self.bridge.value['focus_serial']=self.bridge.value.get('focus_serial',0)+1
        self.bridge.value['camera']='Selected Component'
        self.lifecycle_state(self.bridge.value.get('mode','READY'),getattr(self,'last_component_row',None))
    def _gpu_ocean(self,components,foam=True,time_s=0.,row=None):
        """Upload wave table/static grid only when they change; per frame only small uniforms."""
        from marine_sat_sim.visualization.gpu_ocean import wave_table_v2
        quality=self.bridge.value.get('quality','MEDIUM')
        amount={'LOW':0.45,'MEDIUM':1.,'HIGH':1.15}.get(quality,1.)
        key=(np.asarray(components['amplitudes']).tobytes(),np.asarray(components['phases']).tobytes(),float(components['direction_rad']),amount)
        if key!=self._ocean_key:
            sea=_SEA_CACHE.get(key)
            if sea is None:                 # foam calibration costs ~0.13 s: once per sea state
                sea=wave_table_v2(components,amount)
                if len(_SEA_CACHE)>=8:_SEA_CACHE.pop(next(iter(_SEA_CACHE)))
                _SEA_CACHE[key]=sea
            table=sea['table']
            self.ocean_waves.setSize(QSize(table.shape[1],table.shape[0]))
            self.ocean_waves.setTextureData(QByteArray(np.ascontiguousarray(table).tobytes()))
            hs=float(sea['hs']);w=sea['targets']['whitecap_fraction']
            self.ocean_sea=sea
            self.ocean_uniforms=dict(recordedCount=float(sea['recorded']),detailCount=float(sea['detail']),
                shortCount=float(sea['short']),heading=float(sea['heading']),hs=hs,
                foamThreshold=float(sea['foam_threshold']),normalStrength=float(sea['normal_strength']),
                streakLevel=float(np.clip((w-.002)*60.,0.,1.)),seaLevel=float(np.clip(hs/4.,0.,1.)))
            self._ocean_key=key;self._ocean_static=None
        if self._ocean_static is not self.surface:
            v=self.surface.vertices.copy();v[:,1]=0.;n=np.tile([0.,1.,0.],(len(v),1))
            hs=self.ocean_uniforms['hs'];reach=2.5*hs+1.5
            lo,hi=v.min(axis=0),v.max(axis=0);lo[1],hi[1]=-reach,reach;lo[0]-=2.;lo[2]-=2.;hi[0]+=2.;hi[2]+=2.
            self.ocean.assign(v,normals=n,colors=np.ones((len(v),4)),bounds=(lo,hi))
            self._ocean_static=self.surface
        fields=dict(ocean_gpu=True,ocean_time=float(time_s),ocean_foam=bool(foam),**{'ocean_'+k:v for k,v in self.ocean_uniforms.items()})
        fields.update(self._contact_fields(row))
        wind=float(self.bridge.value.get('wind_heading',45.) or 0.)
        fields['ocean_wind_dir']=float(np.deg2rad(wind))
        return fields
    def _life_fields(self,row,frame,gpu):
        """OCEAN LIFE presentation rows for this frame. Fish follow the same visual sea (reference_surface_v2
        mirror of the GPU surface) and are suppressed during service / installation close-ups. VISUAL ONLY."""
        from marine_sat_sim.visualization.ocean_life import OceanLife
        level=str(frame.get('ocean_life','NORMAL') or 'OFF').upper()
        suppressed=bool(frame.get('ocean_life_suppressed',False))
        hs=float(self.ocean_uniforms.get('hs',1.)) if hasattr(self,'ocean_uniforms') else 1.
        key=(level,round(hs,3))
        if level=='OFF' or not frame.get('has_waves'):
            self.life=None;self.life_key=None
            return dict(fish=[],fish_count=0,ocean_life_suppressed=suppressed)
        if self.life is None or self.life_key!=key:
            self.life=OceanLife(level,seed=11,hs_m=hs);self.life_key=key
        if suppressed:
            return dict(fish=[],fish_count=0,ocean_life_suppressed=True)
        sea=getattr(self,'ocean_sea',None)
        if gpu and sea is not None:
            from marine_sat_sim.visualization.gpu_ocean import reference_surface_v2
            t=float(row['time_s'])
            def surface(x,z):return reference_surface_v2(x,z,t,sea)[0][:,1]
        else:
            surface=None
        self.life.step(float(row['time_s']),(float(row['vessel_surge_m']),float(row['vessel_sway_m'])),float(row['vessel_yaw_rad']),surface)
        rows=self.life.frame()
        return dict(fish=rows,fish_count=len(rows),ocean_life_suppressed=False)
    def _contact_fields(self,row):
        """Vessel pose for the footprint/contact band and bow-motion driven contact/spray levels.
        Sources: the presented vessel pose and the recorded body rates of the scientific sample.
        Visual only; no CFD, slamming or spray physics is claimed."""
        sea=float(self.ocean_uniforms.get('seaLevel',0.));hs=float(self.ocean_uniforms.get('hs',0.))
        if row is None:
            return dict(ocean_vesselX=0.,ocean_vesselZ=0.,ocean_vesselYaw=0.,ocean_contactLevel=.15+.55*sea if hs>.05 else 0.,
                        spray_rate=0.,bow_down_m_s=0.)
        sci=row.get('sample_row') or row
        x,z=float(row['vessel_surge_m']),float(row['vessel_sway_m'])
        bow=float(sci.get('vessel_w_m_s',0.) or 0.)-float(sci.get('vessel_q_rad_s',0.) or 0.)*12.5
        contact=(.15+.55*sea+.30*float(np.clip(abs(bow)/1.2,0.,1.)))*(1. if hs>.05 else 0.)
        spray=220.*float(np.clip((bow-.35)/.9,0.,1.))*float(np.clip((hs-1.2)/2.,0.,1.))
        return dict(ocean_vesselX=x,ocean_vesselZ=z,ocean_vesselYaw=float(row['vessel_yaw_rad']),
                    ocean_contactLevel=float(np.clip(contact,0.,1.)),spray_rate=spray,bow_down_m_s=bow)
    def _assign_ocean(self,vertices,normals,components,foam=True,time_s=0.):
        if getattr(self,'gpu_ocean',False) and components is not None:
            self.bridge.value.update(self._gpu_ocean(components,foam,time_s,getattr(self,'last_component_row',None)));return
        from marine_sat_sim.application.visual_geometry import water_colors
        quality=self.bridge.value.get('quality','MEDIUM')
        amount={'LOW':0.45,'MEDIUM':1.,'HIGH':1.15}.get(quality,1.)
        vis_v,vis_n=visual_sea_detail(vertices,normals,float(time_s),amount=amount,components=components)
        colors=water_colors(vis_v,vis_n,components,foam and quality!='LOW')
        self.ocean.assign(vis_v,normals=vis_n,colors=colors,bounds=([-5200.,float(vis_v[:,1].min()),-5200.],[5200.,float(vis_v[:,1].max()),5200.]))

    def ready_preview(self,project):
        """Static display at t = 0. Samples the visual sea only. Does not integrate."""
        from marine_sat_sim.application.service import replay_wave_components
        self._rest_project=project
        ocean=next((c.parameters for c in project.graph.components if c.type=='ocean'),None)
        if ocean is not None:
            waves={k:ocean[k] for k in ('hs_m','tp_s','gamma','bins','seed','direction_rad','omega_min','omega_max')}
            components=replay_wave_components({'configuration':{'waves':waves}})
            self.preview_components=components
            wind=next((c.parameters for c in project.graph.components if c.type=='wind'),None)
            if wind is not None:
                toward=project.experiment_overrides.get('scenario.wind_heading_rad',wind['direction'])
                self.bridge.value.update(wind_fields(wind['speed'],toward))
            vertices,normals=self.surface.sample(components,0.)
            self._assign_ocean(vertices,normals,components,True,time_s=0.)
            self.bridge.value.update(has_waves=True,mode='READY',preview=True,sea=f'SYNTHETIC PREVIEW · Hs {waves["hs_m"]:g} m / Tp {waves["tp_s"]:g} s',
                visual_fallback_active=visual_fallback_active(),environment='DAY_CLEAR',
                physical_ocean=f'Hs {waves["hs_m"]} m / Tp {waves["tp_s"]} s',
                visual_ocean=f'Hs {waves["hs_m"]} m / Tp {waves["tp_s"]} s · VISUAL SEA REPRESENTATION — NOT HYDRODYNAMIC INPUT',
                synchronization='PARAMETER_LINKED',
                hs_visual_m=float(waves['hs_m']), tp_visual_s=float(waves['tp_s']),
                wave_heading_rad=float(waves['direction_rad']))
            # Static READY preview: ocean life placed once at t = 0 (it moves only while a run is presented).
            self.life=None;self.life_key=None
            self.bridge.value.update(self._life_fields(dict(time_s=0.,vessel_surge_m=0.,vessel_sway_m=0.,vessel_yaw_rad=0.),self.bridge.value,
                                                       getattr(self,'gpu_ocean',False)))
            self.apply_scientific_labels(project)
        self.publish_startup_rest()
    def update_wind(self,project):
        """Wind input changed: refresh only the TRUE WIND presentation fields (no sea resampling)."""
        wind=next((c.parameters for c in project.graph.components if c.type=='wind'),None)
        if wind is None:return
        toward=project.experiment_overrides.get('scenario.wind_heading_rad',wind['direction'])
        self.bridge.value.update(wind_fields(wind['speed'],toward));self.bridge.changed.emit()
    def publish_startup_rest(self,camera=None):
        """Show the loaded vessel and antenna at rest. Not a solver row."""
        from marine_sat_sim.visualization.startup_view import startup_rest_frame
        from marine_sat_sim.visualization.visual_asset import research_vessel_descriptor
        project=getattr(self,'_rest_project',None)
        hs,tp,heading,yaw=1.0,7.0,0.0,0.0
        if project is not None:
            values={c.type:c.parameters for c in project.graph.components}
            ocean=values.get('ocean');vessel=values.get('vessel')
            if ocean is not None:
                hs,tp,heading=float(ocean['hs_m']),float(ocean['tp_s']),float(ocean['direction_rad'])
            if vessel is not None:
                yaw=float(vessel.get('heading',0.0))
        if getattr(self,'_watch_descriptor',None) is None:
            self._watch_descriptor=research_vessel_descriptor()
        anchors={item.id:item.position_m for item in self._watch_descriptor.anchors}
        frame=startup_rest_frame(
            visual_id=getattr(self,'visual_vessel_id',None),
            mesh_ok=bool(getattr(self,'vessel_mesh_ok',False)),
            camera=camera or self.bridge.value.get('camera') or 'FOLLOW',
            hud_mode=self.bridge.value.get('hud_mode') or 'ENGINEERING',
            quality=self.bridge.value.get('quality') or 'MEDIUM',
            hs_m=hs,tp_s=tp,wave_heading_rad=heading,vessel_yaw_rad=yaw,
            anchors=anchors,has_waves=bool(self.bridge.value.get('has_waves')))
        requested=camera or self.bridge.value.get('camera')
        if requested in ('WIND INSTRUMENT','SEA LEVEL'):            # visual-only views; not product camera presets
            frame['camera']=requested
            first,_,rest=str(frame.get('hud_text','')).partition('\n')
            for word in ('FOLLOW','FREE'):
                if '   '+word in first:first=first.replace('   '+word,'   '+requested,1);break
            frame['hud_text']=first+('\n'+rest if rest else '')
        note=getattr(self,'inspection_note',None)
        if note:
            frame['identity_banner']=str(note)+'\n'+frame['identity_banner']
        self.propeller_clock.reset()
        frame.update(self.propeller_clock.frame_fields())
        self.bridge.value.update(frame)
        if self.assembly is not None:
            self.bridge.value.update(self.component_frame())
        self.bridge.changed.emit()
    def set_overlays(self,enabled): self.bridge.value['overlays']=enabled; self.bridge.changed.emit()
    def set_option(self,key,value):
        if key=='quality' and value!=self.bridge.value['quality']:
            self.surface=OceanSurface(value,dense=True)
            self.ocean.indices=self.surface.indices.astype(np.uint32)
            self.ocean.setIndexData(QByteArray(self.ocean.indices.tobytes()));self.last_wave=-1
            self.ocean.assign(self.surface.vertices)
            if self.bridge.value.get('preview') and getattr(self,'preview_components',None) is not None:
                vertices,normals=self.surface.sample(self.preview_components,0.)
                self._assign_ocean(vertices,normals,self.preview_components,True,time_s=0.)
        self.bridge.value[key]=value
        if key in ('visual_waterline_y','boot_stripe_band','visual_draft_offset_m'):
            y=float(self.bridge.value.get('visual_waterline_y',0.) or 0.)
            band=float(self.bridge.value.get('boot_stripe_band',0.38) or 0.38)
            draft=float(self.bridge.value.get('visual_draft_offset_m',0.) or 0.)
            bv,bi=waterline_boot_mesh(waterline_y=y,band=band,visual_draft_offset=draft)
            self.boot.indices=np.asarray(bi,dtype=np.uint32).reshape(-1,3)
            self.boot.setIndexData(QByteArray(self.boot.indices.tobytes()))
            self.boot.assign(bv)
        self.bridge.changed.emit()
    def lifecycle_state(self,state,row=None):
        """Refresh status without advancing or synthesizing a scientific sample."""
        from marine_sat_sim.visualization.watch import hud_readout
        values={key:0. for key in ('time_s','vessel_roll_rad','vessel_pitch_rad','vessel_yaw_rad',
                                    'antenna_azimuth_rad','antenna_elevation_rad')}
        if row:values.update(row)
        frame=self.bridge.value
        sea={'hs_visual_m':frame.get('hs_visual_m',1.),'tp_visual_s':frame.get('tp_visual_s',7.)}
        readout=hud_readout(values,frame.get('camera','FOLLOW'),sea,frame.get('hud_mode','ENGINEERING'),state,
                            vessel='Generic procedural hull' if frame.get('legacy_procedural') else 'Research Vessel II')
        if frame.get('camera')=='Selected Component':readout['text']=readout['text'].replace(readout['camera'],'COMPONENT',1)
        if frame.get('camera') in ('TRACKING','ANTENNA TRACKING','WIND INSTRUMENT','SEA LEVEL'):readout['text']=readout['text'].replace(readout['camera'],frame.get('camera'),1)
        self._hud_base=readout['text'];frame.update(mode=state,hud_text=self._hud_with_result(readout['text'],frame))
        self.bridge.changed.emit()

    def _update_drive_capacity(self):
        """HUD capacity of the drive that produced the shown run (review S1-2): HISTORICAL run -> apply.capacity(project)
        unchanged; ADVANCED run -> the per-axis drivetrain from the run metadata, or no numbers + the stated refusal reason."""
        project=getattr(self,'_drive_project',None)
        if project is None:return
        from marine_sat_sim.drive_design.run_context import hud_capacity
        from marine_sat_sim.drive_design.products import binding_values
        with binding_values():cap,label,note=hud_capacity(project,getattr(self,'run_metadata',None))
        self.bridge.value['drive_capacity']=cap;self.bridge.value['drive_capacity_note']=note
        from marine_sat_sim.drive_design.run_context import capacity_text,is_advanced_run
        from marine_sat_sim.drive_design.apply import capacity_labels
        # both numbers, named: what the run simulates (lossless gear) and what the catalog rates (the HUD margins use the rated one)
        self.bridge.value['drive_capacity_labels']=('' if (note or not cap) else capacity_text(cap) if is_advanced_run(getattr(self,'run_metadata',None)) else capacity_labels(project))
        # HUD drive line of an ADVANCED run names the drivetrain that ran (the DRIVE DESIGN record line would show the wrong capacity)
        if label is None:self._run_drive_line=None
        elif note:self._run_drive_line=f'DRIVE (ADVANCED RUN) · {label} · {note}'
        else:self._run_drive_line=(f"DRIVE (ADVANCED RUN) · {label} · capacity AZ {cap.get('az_available_Nm',float('nan')):.2f} / EL {cap.get('el_available_Nm',float('nan')):.2f} N m"
                                   f" (run metadata) · {self._record_vs_run()}")
        self.bridge.value['drive_status']=self._run_drive_line or getattr(self,'drive_status_line','')
        if label is None:
            from marine_sat_sim.drive_design.apply import active_record
            label=(active_record(project) or {}).get('label','')
        self.bridge.value['drive_design']=label
        view=getattr(self,'run_view',None)
        line=(view or {}).get('drive_line') or getattr(self,'configuration_drive_line',None)
        if line:                                    # replay without a side file (the drive that ran is unknown), or the Component Library's drive: no capacity or margin of the project is shown
            self._run_drive_line=line
            self.bridge.value.update(drive_capacity={},drive_capacity_note=None,drive_capacity_labels='',drive_status=line,drive_design='')
    def set_configuration_drive(self,line):
        """Drive line of an active configuration the project does not hold (the Component Library); None = the project's own."""
        if line==getattr(self,'configuration_drive_line',None):return
        self.configuration_drive_line=line
        self._update_drive_capacity();self.bridge.changed.emit()
    def _record_vs_run(self):
        """Which axes of the run ran the applied drive record (historical binding kept) and which ran their ADVANCED selection: an axis that kept the
        binding ran the record, so the record is not simply 'not the drive that ran'."""
        state=getattr(self,'drive_state','BASELINE')
        record='the BASELINE fixture drive' if state=='BASELINE' else 'the installed MODIFIED drive' if state=='MODIFIED' else f"DRIVE DESIGN record {'SIZED' if state=='VERIFIED' else state}"
        axes=(((getattr(self,'run_metadata',None) or {}).get('advanced') or {}).get('resolved') or {}).get('axes') or {}
        chosen=[a.upper() for a in ('az','el') if (axes.get(a) or {}).get('motor') or (axes.get(a) or {}).get('gear')]
        kept=[a for a in ('AZ','EL') if a not in chosen]
        if not kept:return f'{record} is not the drive that ran'
        if chosen:return f"{record} ran on {' and '.join(kept)} only (historical binding kept); {' and '.join(chosen)} ran its ADVANCED selection"
        return f'{record} ran on both axes (historical binding kept)'
    def set_run_view(self,view):
        """Run on screen (gui/run_gate.hud_view): requirement, drive and result come from its manifest. None = none on screen, the
        preview follows the project."""
        self.run_view=view
        self._apply_requirement(getattr(self,'_drive_project',None))
        self._show_drive_status()
        self._update_drive_capacity()
        frame=self.bridge.value;frame['tracking_colour']=(view or {}).get('colour') or ''
        if view is None:self._tracking_inputs=None;self._hud_base=None
        last=getattr(self,'_tracking_inputs',None)
        if last is not None:
            from marine_sat_sim.visualization.service_sequence import tracking_readout
            sci,sample_t,target_hud=last
            tracking=tracking_readout(sci,getattr(self,'tracking_policy',{}) or {});frame['tracking']=tracking
            frame['tracking_text']=self.run_tracking_text(view,tracking,sci,sample_t,target_hud)
        if getattr(self,'_hud_base',None):frame['hud_text']=self._hud_with_result(self._hud_base,frame)
        self.bridge.changed.emit()
    def _show_drive_status(self):
        """The drive line says what the run on screen said about this drive; a sizing result alone stays labelled as such."""
        project=getattr(self,'_drive_project',None)
        if project is not None:
            from .drive_design import status_line
            self.drive_status_line=status_line(project,(getattr(self,'run_view',None) or {}).get('drive_note'))
    def _hud_with_result(self,text,frame):
        """Run on screen: its result and requirement first, the lines below are INSTANT readings of one sample. The tracking panel leads
        with the same lines when it is shown (both together would not fit a 321 px view)."""
        view=getattr(self,'run_view',None)
        if not view or frame.get('hud_mode') in ('MINIMAL','PAPER'):return text
        tail=[f"RUN MANIFEST {view['manifest_id'][:12]}"] if view.get('manifest_id') else []     # the record the lines above come from
        if frame.get('tracking_visible'):return text         # the tracking panel carries the result, the requirement and the manifest id
        return '\n'.join(self._run_lines(view,frame.get('tracking') or {})+[text]+tail)
    @staticmethod
    def _run_lines(view,tracking):
        """Result (when finished), the one requirement line from the manifest, and a scenario's own lock criterion when it decides the lock."""
        from marine_sat_sim.visualization.service_sequence import RECORDED_CRITERION
        lines=[view['result']] if view.get('result') else []
        if view.get('diagnostic') and not view.get('result'):lines.append(view['diagnostic'])   # finished: the result line carries it
        if view.get('research') and not view.get('result'):lines.append(view['research'])
        lines.append(view['requirement'])
        if tracking.get('tolerance_source')==RECORDED_CRITERION:lines.append(f'LOCK CRITERION {tracking["tolerance"]:.4g}° (RECORDED SCENARIO)')
        return lines
    def _apply_requirement(self,project):
        """Lock policy of the shown data: the run's manifest while a run is on screen, else the project's requirement."""
        view=getattr(self,'run_view',None)
        requirement=view.get('requirement_deg') if view else (getattr(project,'display',None) or {}).get('pointing_requirement_deg')
        policy=dict(getattr(self,'tracking_policy',{}) or {})
        if requirement:policy['pointing_tolerance_rad']=float(np.radians(float(requirement)));policy['criterion_source']='USER-DEFINED POINTING ERROR REQUIREMENT'
        else:policy.pop('pointing_tolerance_rad',None);policy.pop('criterion_source',None)
        self.tracking_policy=policy
    def metadata(self,metadata,mode):
        self.run_metadata=metadata or {}
        # D5: DRIVE DESIGN record active when this run's metadata arrived (run start) = drive the HISTORICAL-binding gains belong to
        project=getattr(self,'_drive_project',None)
        if project is not None:
            from marine_sat_sim.drive_design.apply import active_record
            try:self._run_gain_record=active_record(project)
            except Exception:self._run_gain_record=None
        self._update_drive_capacity()
        config=(metadata or {}).get('configuration',{});wave=config.get('waves',{});sat=config.get('satellite',{})
        policy=dict(config.get('tracking_availability_policy',{}) or {})
        user=dict(getattr(self,'tracking_policy',{}) or {})
        if 'criterion_source' in user:            # user-defined POINTING ERROR REQUIREMENT wins over an absent criterion
            policy['pointing_tolerance_rad']=user['pointing_tolerance_rad'];policy['criterion_source']=user['criterion_source']
        self.tracking_policy=policy
        wind=config.get('wind',{})
        link=ocean_parameter_link(wave.get('hs_m',0.) or 0.,wave.get('tp_s',0.) or 0.,wave.get('direction_rad',0.) or 0.)
        motion_label=('   ·   '+VESSEL_MOTION_LABEL) if self.synthetic_vessel_motion(self.bridge.value) else ''
        self.bridge.value.update(mode=mode,sea=f'Hs {wave.get("hs_m","—")} m   /   Tp {wave.get("tp_s","—")} s   /   Heading {np.rad2deg(wave.get("direction_rad",0)):.0f}°'+motion_label,
            geo=np.rad2deg(sat['longitude_rad']) if 'longitude_rad' in sat else None,
            wave_heading=np.rad2deg(wave.get('direction_rad',0)),wind_heading=np.rad2deg(wind.get('direction_rad',0)),wind_known='direction_rad' in wind,
            physical_ocean=f'Hs {link["physical_ocean"]["hs_m"]} m / Tp {link["physical_ocean"]["tp_s"]} s / dir {np.rad2deg(link["physical_ocean"]["direction_rad"]):.0f}°',
            visual_ocean=f'Hs {link["visual_ocean"]["hs_m"]} m / Tp {link["visual_ocean"]["tp_s"]} s / dir {np.rad2deg(link["visual_ocean"]["direction_rad"]):.0f}° · VISUAL ONLY',
            hs_visual_m=float(wave.get('hs_m') or 0.), tp_visual_s=float(wave.get('tp_s') or 7.),
            wave_heading_rad=float(wave.get('direction_rad') or 0.),
            synchronization=link['synchronization'],environment='DAY_CLEAR',
            visual_fallback_active=visual_fallback_active())
        if 'direction_rad' in wind:
            self.bridge.value.update(wind_fields(wind.get('speed_mps',wind.get('speed',0.)),wind['direction_rad']))
        # Heading indicator from the RUN's own recorded maneuver (config['heading_maneuver'],
        # application/maneuvers.py), so a replay shows the maneuver it recorded and not the
        # editor's current setting. Absent key = the run had no prescribed heading (STRAIGHT).
        self.maneuver_display=self.maneuver_display_from_config(config)
        self.maneuver_display_source='RUN METADATA'
        self.apply_scientific_labels()
    @staticmethod
    def maneuver_display_from_config(config):
        """Heading display fields from a run configuration (read-only use of the recorded
        HeadingProfile.summary() dict written by maneuvers.apply_prescribed_heading)."""
        from marine_sat_sim.application.sea_presets import classify
        wave=(config or {}).get('waves',{}) or {}
        try:
            sea=classify(float(wave.get('hs_m',0.) or 0.),float(wave.get('tp_s',0.) or 0.))
        except Exception:
            sea=''
        maneuver=(config or {}).get('heading_maneuver') or {}
        display=dict(type=str(maneuver.get('type','STRAIGHT') or 'STRAIGHT'),sea=sea,source='RUN METADATA')
        if maneuver:
            final=maneuver.get('final_heading_rad');segs=maneuver.get('segments') or []
            display.update(classification=str(maneuver.get('classification','PRESCRIBED_HEADING_MANEUVER')),
                target_deg=float(np.rad2deg(float(final))) if final is not None else None,
                initial_deg=float(np.rad2deg(float(maneuver.get('initial_heading_rad',0.) or 0.))),
                segments=[(float(s['start_s']),float(s.get('end_s',float(s['start_s'])+float(s.get('duration_s',0.))))) for s in segs])
        return display
    def _apply_watch(self, frame, row, pose, sci=None):
        """Presentation camera and HUD. Does not write the scientific row."""
        from marine_sat_sim.visualization.visual_asset import research_vessel_descriptor
        from marine_sat_sim.visualization.watch import (
            PRODUCT_CAMERAS, hud_readout, visual_sea_state)
        sea = visual_sea_state(
            frame.get('hs_visual_m', 0.0), frame.get('tp_visual_s', 7.0),
            frame.get('wave_heading_rad', 0.0), float(row['time_s']),
            vessel_speed_m_s=float(row.get('vessel_u_m_s', 0.0) or 0.0),
            quality_level=frame.get('quality', 'MEDIUM'))
        frame['visual_sea'] = sea
        frame['visual_ocean'] = (
            f'Hs {sea["hs_visual_m"]:.2f} m / Tp {sea["tp_visual_s"]:.1f} s / '
            f'dir {np.rad2deg(sea["heading_rad"]):.0f}° · {sea["classification"]}')
        camera = frame.get('camera') or 'FOLLOW'
        readout = hud_readout(sci or row, camera if camera in PRODUCT_CAMERAS else 'FOLLOW', sea,
                              frame.get('hud_mode') or 'ENGINEERING', frame.get('mode') or 'READY',
                              vessel='Generic procedural hull' if frame.get('legacy_procedural') else 'Research Vessel II')
        frame['hud_mode'] = readout['mode']
        if camera=='Selected Component':readout['text']=readout['text'].replace(readout['camera'],'COMPONENT',1)
        if camera in ('TRACKING','ANTENNA TRACKING','WIND INSTRUMENT','SEA LEVEL'):readout['text']=readout['text'].replace(readout['camera'],camera,1)
        # Pointing loss explanation from the recorded row (travel limits, actuator saturation,
        # wind torque): shown in every camera, not only the tracking panel. Never invented.
        from marine_sat_sim.visualization.service_sequence import tracking_reason
        reason = tracking_reason(sci or row) if (sci or row).get('pointing_error_deg') is not None else ''
        cap = frame.get('drive_capacity') or {}
        src = sci or row
        # Gate on the same lock verdict as the tracking panel (frame['tracking'], computed by
        # present() before this call): a transient current/voltage limit inside tolerance is a
        # DRIVE LIMIT, not a pointing loss.
        tracking = frame.get('tracking') or {}
        prefix = 'DRIVE LIMIT ACTIVE · ' if tracking.get('locked') else 'POINTING LOSS · '
        if reason and readout['mode'] not in ('MINIMAL', 'PAPER'):
            readout['text'] += '\n' + prefix + reason
            if cap and src.get('az_joint_required_torque_Nm') is not None:
                readout['text'] += (f"\nAZ TORQUE {abs(float(src['az_joint_required_torque_Nm'])):.1f} / {cap['az_available_Nm']:.2f} N m (required / RATED continuous)"
                                    f"   EL TORQUE {abs(float(src['el_joint_required_torque_Nm'])):.1f} / {cap['el_available_Nm']:.2f} N m"
                                    f"   CURRENT AZ {abs(float(src.get('az_motor_current_A', 0.))):.2f} / {cap['az_current_limit_A']:.2f} A · EL {abs(float(src.get('el_motor_current_A', 0.))):.2f} / {cap['el_current_limit_A']:.2f} A")
        elif cap and frame.get('drive_design') and readout['mode'] not in ('MINIMAL', 'PAPER') and src.get('az_joint_required_torque_Nm') is not None:
            # a design with capacity: show the actual margins, never a bare "OK". They are one sample's, not the run's: labelled while a run is on screen
            az_m = cap['az_available_Nm']/max(abs(float(src['az_joint_required_torque_Nm'])), 1e-6); el_m = cap['el_available_Nm']/max(abs(float(src['el_joint_required_torque_Nm'])), 1e-6)
            readout['text'] += (f"\n{'INSTANT ' if getattr(self,'run_view',None) else ''}DRIVE {frame['drive_design']} · torque margin AZ {min(az_m, 99.):.1f}× / EL {min(el_m, 99.):.1f}× · current AZ {abs(float(src.get('az_motor_current_A', 0.))):.2f}/{cap['az_current_limit_A']:.2f} A · EL {abs(float(src.get('el_motor_current_A', 0.))):.2f}/{cap['el_current_limit_A']:.2f} A")
        if frame.get('drive_capacity_labels') and cap and readout['mode'] not in ('MINIMAL', 'PAPER') and src.get('az_joint_required_torque_Nm') is not None:
            readout['text'] += '\nCAPACITY ' + frame['drive_capacity_labels']
        recorded_drive = (getattr(self, 'run_view', None) or {}).get('drive_line')
        if recorded_drive and readout['mode'] not in ('MINIMAL', 'PAPER'):
            readout['text'] += '\n' + recorded_drive
        if frame.get('drive_capacity_note') and readout['mode'] not in ('MINIMAL', 'PAPER') and src.get('az_joint_required_torque_Nm') is not None:
            readout['text'] += '\n' + frame['drive_capacity_note']
        if readout['mode'] not in ('MINIMAL', 'PAPER') and self.synthetic_vessel_motion(frame):
            readout['text'] += '\n' + VESSEL_MOTION_LABEL          # once per HUD, not per line
            frame['vessel_motion_label'] = VESSEL_MOTION_LABEL
        if frame.get('wake_hidden_turn'):
            readout['text'] += '\n' + WAKE_TURN_LABEL
        self._hud_base = readout['text']
        frame['hud_text'] = self._hud_with_result(readout['text'], frame)
        frame['product_camera'] = False
        if frame.get('use_real_vessel') and camera in PRODUCT_CAMERAS:
            authority = self._orbit()
            if authority.camera != camera and camera != 'FREE':
                descriptor = getattr(self, '_watch_descriptor', None)
                if descriptor is None:
                    descriptor = research_vessel_descriptor()
                    self._watch_descriptor = descriptor
                anchors = {item.id: item.position_m for item in descriptor.anchors}
                mount = frame.get('mount') or anchors['ANTENNA_MOUNT_01']
                authority.select(camera, pose['position'], pose['vessel_rotation'], mount, anchors)
            frame['camera_focus'] = authority.frame_focus(pose['position'])
            frame.update(authority.consume_seed())
        if not frame.get('vessel_mesh_ok', True) and frame.get('use_real_vessel') is False and frame.get('watch_status') == 'FAIL':
            frame['hud_text'] = 'VISUALIZATION FAILED\n' + str(frame.get('identity_banner') or '')
    def present(self,row,components=None):
        frame=dict(self.bridge.value);frame.update(scene_snapshot(row))
        # Readouts use the scientific SAMPLE time; the pose may be a visual interpolation.
        sci=row.get('sample_row') or row  # scientific sample: every numeric readout uses it
        sample_t=float(sci['time_s'])
        frame['sample_time_s']=sample_t;frame['visual_time_s']=float(row['time_s'])
        frame['visual_interpolated']=bool(row.get('visual_interpolated',False))
        from marine_sat_sim.visualization.visual_asset import view_decision, identity_banner, qt_pose
        from marine_sat_sim.visualization.research_vessel_mesh import mount_local_m, VISUAL_ID
        pose=qt_pose({'vessel':{'pose':{
            'position_ned_m':[float(row['vessel_surge_m']),float(row['vessel_sway_m']),float(row['vessel_heave_m'])],
            'orientation_rad':[float(row['vessel_roll_rad']),float(row['vessel_pitch_rad']),float(row['vessel_yaw_rad'])]}},
            'antenna':{'azimuth_rad':float(row['antenna_azimuth_rad']),'elevation_rad':float(row['antenna_elevation_rad'])}})
        frame['azimuth_deg']=float(np.rad2deg(row['antenna_azimuth_rad']))
        frame['elevation_deg']=float(np.rad2deg(row['antenna_elevation_rad']))
        decision=view_decision(getattr(self,'visual_vessel_id',VISUAL_ID),getattr(self,'vessel_mesh_ok',False))
        if decision['use_real_vessel']:
            from marine_sat_sim.math.rotations import euler_rotation
            local=np.array(mount_local_m(),float)
            rotation=P@euler_rotation(float(row['vessel_roll_rad']),float(row['vessel_pitch_rad']),float(row['vessel_yaw_rad']))@P.T
            frame['mount']=local.tolist()
            frame['mount_world']=(np.array(pose['position'])+rotation@local).tolist()
        frame['use_real_vessel']=decision['use_real_vessel']
        frame['legacy_procedural']=decision['legacy_procedural']
        frame['identity_banner']=identity_banner(decision)+(
            f"\nACTUAL AZ (body) {np.rad2deg(float(sci['antenna_azimuth_rad'])):.1f}°"
            f"\nACTUAL EL (body) {np.rad2deg(float(sci['antenna_elevation_rad'])):.1f}°"
            f"\nt {sample_t:.3f} s")
        note=getattr(self,'inspection_note',None)
        if note:
            frame['identity_banner']=str(note)+'\n'+frame['identity_banner']
        frame['watch_status']=decision['watch']
        frame['vessel_mesh_ok']=bool(getattr(self,'vessel_mesh_ok',False))
        frame['rest_frame']=False
        self.last_component_row=row
        if self.assembly is not None:frame.update(self._component_frame_cached(row))
        frame['has_waves']=bool(decision['use_real_vessel'] or components is not None or frame.get('preview'));frame['preview']=False
        # Lock verdict first (same readout as the tracking panel) so the HUD gate in _apply_watch
        # agrees with it; the recorded row's own criterion wins over the policy (D-01).
        from marine_sat_sim.visualization.service_sequence import tracking_readout
        policy=getattr(self,'tracking_policy',{}) or {}
        tracking=tracking_readout(sci,policy);frame['tracking']=tracking
        frame['maneuver_phase']=self._maneuver_phase(row)
        frame['wake_hidden_turn']=bool(frame['maneuver_phase']=='TURNING')
        self._apply_watch(frame, row, pose, sci)
        yaw_hdg=float(np.rad2deg(sci['vessel_yaw_rad']))%360.   # display convention HDG 0-360; CSV keeps the unwrapped yaw
        frame['hud']=(f't {sample_t:7.3f} s     R/P/Y {np.rad2deg(sci["vessel_roll_rad"]):.2f}° / {np.rad2deg(sci["vessel_pitch_rad"]):.2f}° / {yaw_hdg:.2f}°'
            f'\nAZ (body) {np.rad2deg(sci["antenna_azimuth_rad"]):.2f}°   EL (body) {np.rad2deg(sci["antenna_elevation_rad"]):.2f}°  (actual plant)'
            f'     I AZ/EL {sci["az_motor_current_A"]:.3f} / {sci["el_motor_current_A"]:.3f} A'
            f'\nHeave {sci["vessel_heave_m"]:.3f} m (NED)   ·   Pointing {sci["pointing_error_deg"]:.4f}°   ·   RF NOT IMPLEMENTED'
            + ('   ·   VISUAL_FALLBACK_ACTIVE' if frame.get('visual_fallback_active') else ''))
        from .advanced import hud_lines as advanced_hud_lines
        from .advanced import PREVIOUS_GAINS_WARNING
        adv=(advanced_hud_lines(sci,getattr(self,'run_metadata',None),self._run_gain_record) if hasattr(self,'_run_gain_record')
             else advanced_hud_lines(sci,getattr(self,'run_metadata',None)))
        if adv:frame['hud']+='\n'+'\n'.join(adv)
        frame['advanced_mode']=bool(adv);frame['advanced_alert']=bool(adv) and any('NOT A SENSOR' in line or PREVIOUS_GAINS_WARNING in line for line in adv)
        if getattr(self,'_run_drive_line',None):frame['hud']+='\n'+self._run_drive_line
        elif getattr(self,'drive_state','BASELINE')!='BASELINE':frame['hud']+='\n'+self.drive_status_line
        geo=frame.get('geo');frame['target_hud']=(f'GEO {geo:.1f}°' if geo is not None else 'ORBIT STATE numerical')+f'  ·  TARGET AZ (body) {np.rad2deg(sci["target_azimuth_rad"]):.2f}° / EL (body) {np.rad2deg(sci["target_elevation_rad"]):.2f}°\nVISUAL MARKER ≠ ORBIT STATE · solid = actual boresight / dashed = required LOS'
        frame['wake_visible']=bool(frame.get('foam',True) and frame.get('quality')!='LOW')
        frame['visual_fallback_active']=visual_fallback_active()
        from marine_sat_sim.visualization.antenna_reference import antenna_references
        frame.update(antenna_references(row,frame['mount'],float(frame.get('visual_draft_offset_m',0.) or 0.)))
        origin=np.array(frame['aperture_world'])
        frame['los_marker']=(origin+np.array(frame['target'])*12.).tolist()
        frame.update(self._heading_fields(row,frame))
        view=getattr(self,'run_view',None);self._tracking_inputs=(sci,sample_t,frame['target_hud'])
        frame['tracking_text']=self.run_tracking_text(view,tracking,sci,sample_t,frame['target_hud']) if view else self.tracking_text(tracking,sci,policy,sample_t,frame['target_hud'])
        target=np.array(frame['target']);dashes=[]
        for d in np.arange(0.,12.,.65):dashes.extend([origin+target*d,origin+target*(d+.38)])
        self.target.assign(dashes)
        self.bore.assign([origin,origin+np.array(frame['boresight'])*9])
        # NAVIGATION WAKE needs forward speed. Source: recorded forward speed (u_m_s/v_m_s) or the
        # explicit, labelled visual illustration setting. Seakeeping oscillation of surge/sway is
        # NOT forward speed and no longer drives a wake (zero-speed scenarios show none).
        speed=visual_speed_xy(row)
        illustrated=float(frame.get('visual_illustrated_speed_m_s',0.) or 0.)
        speed=max(speed,illustrated)
        frame['wake_source']=('ILLUSTRATED SPEED (visual setting)' if illustrated>0.05 and illustrated>=visual_speed_xy(row)
                              else 'RECORDED FORWARD SPEED' if speed>0.05 else 'NONE · forward speed 0 m/s')
        gate=float(np.clip((speed-0.28)/0.70,0,1))
        if frame.get('wake_hidden_turn') and gate>0.:
            # No trajectory/track exists for a prescribed heading maneuver (maneuvers.py); a wake
            # rotating rigidly with the hull would be an invention -> hidden while TURNING (A2-04).
            gate=0.;frame['wake_source']=WAKE_TURN_LABEL
        frame['wake_gate']=gate
        frame['wake_visible']=bool(frame.get('foam',True) and frame.get('quality')!='LOW' and gate>0.04)
        if illustrated>0.05:
            frame['hud']+=f'\n{VISUAL_WAKE_CLASSIFICATION} · illustrated speed {illustrated:.1f} m/s (not hydro)'
        frame['wake_classification']=VISUAL_WAKE_CLASSIFICATION
        from marine_sat_sim.visualization.propeller_visual import sync_presentation
        sync_presentation(self.propeller_clock, frame.get('mode'), float(row['time_s']))
        frame.update(self.propeller_clock.frame_fields())
        gpu=getattr(self,'gpu_ocean',False) and components is not None
        if gpu:frame.update(self._gpu_ocean(components,frame['foam'] and frame['quality']!='LOW',row['time_s'],row))
        frame.update(self._life_fields(row,frame,gpu))
        import time as _time
        _t=_time.perf_counter()
        self.bridge.value=frame; self.bridge.changed.emit(); self.frame_updates+=1
        self.emit_ms=(_time.perf_counter()-_t)*1000.  # QML binding update cost (diagnostics)
        if gpu:self.last_wave=row['time_s']
        # CPU fallback sea (MARINESAT_CPU_OCEAN=1): unchanged per-frame visual sampling.
        if components is not None and not gpu:
            vertices,normals=self.surface.sample(components,row['time_s'])
            self.last_wave=row['time_s']
            self._assign_ocean(vertices,normals,components,frame['foam'] and frame['quality']!='LOW',time_s=row['time_s'])
        if not frame['wake_visible']:
            # Wake/foam meshes are hidden below the illustrated-speed gate: no hidden work.
            return
        (wv,wi),(cv,ci)=wake_layers_ned(row,speed,frame['quality'])
        wc,cc=wake_layer_colors(row,speed,frame['quality'])
        wv=drape_visual_wake((P@np.asarray(wv).T).T,components,row['time_s'])
        cv=drape_visual_wake((P@np.asarray(cv).T).T,components,row['time_s'])
        self.wake.indices=np.asarray(wi,dtype=np.uint32).reshape(-1,3)
        self.wake.setIndexData(QByteArray(self.wake.indices.tobytes()))
        self.wake.assign(wv,colors=wc)
        self.wake_core.indices=np.asarray(ci,dtype=np.uint32).reshape(-1,3)
        self.wake_core.setIndexData(QByteArray(self.wake_core.indices.tobytes()))
        self.wake_core.assign(cv,colors=cc)
        fv,fi,_=contact_system_vessel(speed,quality=frame['quality'])
        self.foam_ribbon.indices=np.asarray(fi,dtype=np.uint32).reshape(-1,3)
        self.foam_ribbon.setIndexData(QByteArray(self.foam_ribbon.indices.tobytes()))
        self.foam_ribbon.assign(fv)
        sv,si,sc=stern_source_foam(speed,quality=frame['quality'])
        self.stern_foam.indices=np.asarray(si,dtype=np.uint32).reshape(-1,3)
        self.stern_foam.setIndexData(QByteArray(self.stern_foam.indices.tobytes()))
        self.stern_foam.assign(sv,colors=sc)
    def reset_display(self):
        self.propeller_clock.reset()
        defaults=SceneBridge().value
        # Keep the operator's presentation state across Reset. A display key the bridge has never carried
        # (e.g. an option added to DISPLAY_DEFAULTS later) falls back to its default instead of raising.
        current=self.bridge.value
        defaults.update({k:(current[k] if k in current else DISPLAY_DEFAULTS[k]) for k in ['camera','overlays',*DISPLAY_DEFAULTS,'component_nodes','component_ids','selected_component','slot_markers','component_labels','acquired_vessel','acquired_dish','vessel_visual','antenna_visual','physical_vessel','hydro_model','sky_available'] if k in current or k in DISPLAY_DEFAULTS})
        defaults.update(self.propeller_clock.frame_fields())
        self.bridge.value=defaults;self.bridge.changed.emit();self.last_wave=-1
        self.target.assign([[0,5,0],[0,5,0]]);self.bore.assign([[0,5,0],[0,5,0]])

    def install_components(self,project):
        from marine_sat_sim.drive_design.apply import visual_assembly
        # Visual-only copy: an applied DRIVE DESIGN shows its candidate motors on the same semantic seats
        # (presentation); the project's own engineering assembly is untouched.
        self.assembly=visual_assembly(project).model_copy(deep=True)
        self.component_types={c.type:c.id for c in project.graph.components}
        self._drive_project=project
        self._update_drive_capacity()
        from .drive_design import status_state
        self.drive_state=status_state(project);self._show_drive_status()
        self.bridge.value['drive_status']=self.drive_status_line;self.bridge.value['drive_state']=self.drive_state   # QML may colour UNVERIFIED amber / FAIL red
        self._apply_requirement(project)
        self.bridge.value.update(self.component_frame(self.last_component_row));self.bridge.changed.emit()

    @staticmethod
    def synthetic_vessel_motion(frame):
        """True when the presented vessel motion comes from the synthetic oscillator fixture
        (every executable scenario today; detected from the configuration labels, never assumed silently)."""
        text=' '.join(str(frame.get(k,'') or '') for k in ('physical_vessel','hydro_model')).upper()
        return ('SYNTHETIC' in text) or ('NOT A HULL' in text) or not text.strip()
    @staticmethod
    def tracking_text(tracking,sci,policy,sample_t,target_hud):
        """Tracking panel text. The criterion is labelled with the source tracking_readout actually
        used (recorded scenario criterion vs. policy). A user POINTING ERROR REQUIREMENT that did NOT
        decide the lock of this run is evaluated separately against the same error value (D-01)."""
        from marine_sat_sim.visualization.service_sequence import RECORDED_CRITERION
        source=tracking.get('tolerance_source')
        limit=(f'{tracking["tolerance"]:.4g}° ({source})' if tracking['tolerance'] is not None else 'NOT DEFINED')
        error=float(sci['pointing_error_deg']) if sci.get('pointing_error_deg') is not None else float('nan')
        lines=[tracking['state']]
        if tracking.get('reason'):lines.append('WHY: '+tracking['reason'])
        lines.append(f'Pointing error {error:.4f}° · criterion {limit}')
        user=(policy or {}).get('pointing_tolerance_rad');user_source=str((policy or {}).get('criterion_source') or '')
        if user is not None and 'USER' in user_source.upper() and source==RECORDED_CRITERION:
            user_deg=float(np.degrees(float(user)))
            verdict='USER REQUIREMENT MET' if np.isfinite(error) and error<=user_deg else 'USER REQUIREMENT NOT MET'
            lines.append(f'user requirement {user_deg:.4g}° NOT the lock criterion of this run (recorded {tracking["tolerance"]:.4g}°) · {verdict}')
        lines.append(f'Time {sample_t:.3f} s · AZ (body) {np.rad2deg(sci["antenna_azimuth_rad"]):.2f}° · EL (body) {np.rad2deg(sci["antenna_elevation_rad"]):.2f}°')
        lines.append(target_hud);lines.append('GEOMETRIC ONLY · RF NOT IMPLEMENTED')
        return '\n'.join(lines)
    @staticmethod
    def run_tracking_text(view,tracking,sci,sample_t,target_hud):
        """Tracking panel of a run on screen: the result first, one requirement line from the manifest, then what is INSTANT."""
        error=float(sci['pointing_error_deg']) if sci.get('pointing_error_deg') is not None else float('nan')
        lines=Viewport._run_lines(view,tracking)
        lines.append('INSTANT: '+tracking['state'])
        if tracking.get('reason'):lines.append('WHY: '+tracking['reason'])
        lines.append(f'Pointing error {error:.4f}° · t {sample_t:.3f} s')
        lines.append(target_hud);lines.append('GEOMETRIC ONLY · RF NOT IMPLEMENTED')
        if view.get('manifest_id'):lines.append(f"RUN MANIFEST {view['manifest_id'][:12]}")
        return '\n'.join(lines)
    def _maneuver_phase(self,row):
        info=getattr(self,'maneuver_display',None) or {}
        segs=info.get('segments') or []
        t=float(row.get('sample_time_s',row['time_s']))
        return ('TURNING' if any(a<=t<=b for a,b in segs) else
                'HOLDING COURSE' if segs and t>max(b for _,b in segs) else
                'BEFORE TURN' if segs else 'STRAIGHT')
    def _heading_fields(self,row,frame):
        """Heading indicator / course marker / TRUE LOS azimuth (NED). Presentation only."""
        yaw=float(row['vessel_yaw_rad']);los=P.T@np.asarray(frame['target'],float)
        info=getattr(self,'maneuver_display',None) or {}
        fields=dict(heading_deg=float(np.rad2deg(yaw))%360.,yaw_rate_deg_s=float(np.rad2deg(row.get('vessel_r_rad_s',0.) or 0.)),
            los_az_ned_deg=float(np.rad2deg(np.arctan2(los[1],los[0])))%360.,
            antenna_az_body_deg=float(np.rad2deg(row['antenna_azimuth_rad'])),
            maneuver_type=info.get('type','STRAIGHT'),maneuver_classification=info.get('classification',''),
            course_target_deg=(float(info['target_deg'])%360.) if info.get('target_deg') is not None else None,
            sea_preset=info.get('sea',''))
        fields['maneuver_phase']=self._maneuver_phase(row)
        fields['maneuver_source']=info.get('source','PROJECT')
        return fields
    def _component_frame_cached(self,row):
        """Presentation cache: NORMAL-mode nodes are built once and re-placed per AZ by
        rotate_assembly_nodes (same formula as assembly_nodes). Service sequences, exploded
        view and candidates always rebuild every frame."""
        az=float((row or {}).get('antenna_azimuth_rad',0.))
        live=bool(getattr(self,'service_sequence',None)) or getattr(self,'service_mode','NORMAL')!='NORMAL'
        instances=tuple((i.id,i.definition_id) for i in self.assembly.instances.values()) if self.assembly is not None else ()
        key=(id(self.assembly),instances,tuple(sorted(self.component_types.items())) if isinstance(self.component_types,dict) else None,
             bool(self.bridge.value.get('use_real_vessel')),tuple(self.bridge.value.get('mount') or ()),id(getattr(self,'service_candidate',None)))
        key=key+(bool(self.bridge.value.get('radome_visible')),)
        cached=getattr(self,'_component_cache',None)
        if not live and cached is not None and cached[0]==key:
            if abs(cached[1]-az)<1e-12:return cached[2]
            if self.bridge.value.get('use_real_vessel'):
                # NORMAL mode: static fields and lead states do not depend on AZ (leads are
                # AZ-stage children in QML); only the AZ-stage housing placement rotates.
                from marine_sat_sim.visualization.bench_components import rotate_assembly_nodes
                result=dict(cached[2],component_nodes=rotate_assembly_nodes(cached[2]['component_nodes'],self.bridge.value['mount'],az))
                self._component_cache=(key,az,result);return result
        result=self.component_frame(row)
        self._component_cache=None if live else (key,az,result)
        return result
    def component_frame(self,row=None):
        if self.bridge.value.get('use_real_vessel'):
            from marine_sat_sim.visualization.bench_components import assembly_nodes
            nodes=assembly_nodes(self.assembly,self.component_types,self.bridge.value['mount'],
                                 (row or {}).get('antenna_azimuth_rad',0.))
            nodes=self.service_nodes(nodes,row)
            leads=self._update_attachments(nodes) if hasattr(self,'attachment_leads') else {}
            return dict(component_nodes=nodes,component_ids=self.component_types,attachment_leads=leads)
        from marine_sat_sim.application.scene import P,quaternion
        from marine_sat_sim.math.rotations import Rz,Ry,euler_rotation
        az=(row or {}).get('antenna_azimuth_rad',0.);el=(row or {}).get('antenna_elevation_rad',0.)
        nodes=[]
        for i in self.assembly.instances.values():
            kind=next((k for k,v in self.component_types.items() if v==i.id),None)
            if kind not in ('az_motor','el_motor','gearbox','encoder','imu','current_sensor'):continue
            d=self.assembly.definitions[i.definition_id];install=i.installation
            rotation={'vessel_body':np.eye(3),'mount':np.eye(3),'az_frame':Rz(az),'el_frame':Rz(az)@Ry(el)}[install.parent_frame]
            origin=np.zeros(3) if install.parent_frame=='vessel_body' else np.array([0.,0.,-5.])
            position=origin+rotation@np.asarray(install.position_m)
            # Origin IMU gets a visible generic housing above the deck; this is
            # an explicit visual offset only, not a claimed sensor relocation.
            if kind=='imu' and not any(install.position_m):position=position+np.array([1.,0.,-1.8])
            size=d.visual.display_size_m
            nodes.append(dict(instanceId=i.id,kind=kind,label=d.name,position=(P@position).tolist(),rotation=quaternion(P@rotation@euler_rotation(*install.orientation_rpy_rad)@P.T),
                size=[size[0]/100,size[2]/100,size[1]/100],color=d.visual.color,isMotor=d.visual.template=='motor',shape='#Cylinder' if d.visual.template=='gearbox' else '#Cube'))
        return dict(component_nodes=self.service_nodes(nodes,row),component_ids=self.component_types)

    def service_nodes(self,nodes,row=None):
        from marine_sat_sim.visualization.service_sequence import offset_nodes
        return offset_nodes(nodes,getattr(self,'service_mode','NORMAL'),(row or {}).get('antenna_azimuth_rad',0.),getattr(self,'service_sequence',None),getattr(self,'service_candidate',None))

    def refresh_service(self):
        self.bridge.value.update(self.component_frame(getattr(self,'last_component_row',None)))
        self.bridge.value['service_mode']=getattr(self,'service_mode','NORMAL')
        self.bridge.value['installation_active']=bool(getattr(self,'service_sequence',None))
        self.bridge.changed.emit()

    def apply_scientific_labels(self,project=None):
        from marine_sat_sim.application.visual_catalog import production_visuals
        visuals=production_visuals()
        update=dict(vessel_visual=visuals['vessel'].attribution,antenna_visual=visuals['antenna'].attribution,
                    sky_available=resolved_sky_path().is_file(),visual_fallback_active=visual_fallback_active())
        if project is not None:
            from marine_sat_sim.application.modular import composition_summary
            summary=composition_summary(project)
            update.update(physical_vessel=summary['Physical Vessel'],hydro_model=summary['Hydrodynamic Model'],
                          vessel_visual=summary['Visual Vessel'])
        self.bridge.value.update(update)

    def select_component(self,identity):
        self.bridge.value['selected_component']=identity;self.bridge.changed.emit()

    def show_slots(self,enabled):
        from marine_sat_sim.application.scene import P
        markers=[]
        if enabled and self.assembly:
            for slot in self.assembly.slots.values():
                if 'IMU' in slot.allowed_categories and slot.placement_support=='SUPPORTED':
                    position=P@np.asarray(slot.transform.position_m)
                    markers.append(dict(slotId=slot.id,label=slot.name,position=position.tolist()))
        self.bridge.value['slot_markers']=markers;self.bridge.changed.emit()
