"""Vessel-local VISUAL_ONLY deck adapters derived from loaded geometry.

XY is an explicitly selected visual installation site, not an OEM dimension.
Z comes from the vessel surface, never the antenna/radome or vessel AABB top.
"""
import math
import hashlib
import json
from pathlib import Path
from .vessel_runtime import IDS
from marine_sat_sim.locations import resource_root

SITES = {
    IDS[0]: ('bridge', None),  # center of the actual procedural bridge roof
    IDS[1]: ('ResearchVesselII', (-491.690322, 4.792496)),  # saved ant_foundation site
    IDS[2]: ('MarijemBetV3', (-800., 0.)),  # retained selected installation XY
}


def source_signature(u, actor):
    """Verify the reviewed mesh bytes and local visual adapter, not scientific data."""
    component=actor.get_editor_property('root_component')
    def rounded(v,keys):return [round(float(getattr(v,k)),6) for k in keys]
    signature={key:rounded(component.get_editor_property(key),axes) for key,axes in (
        ('relative_location',('x','y','z')),('relative_rotation',('pitch','yaw','roll')),
        ('relative_scale3d',('x','y','z')))}
    assets=[]
    for mesh_component in actor.get_components_by_class(u.StaticMeshComponent):
        mesh=mesh_component.get_editor_property('static_mesh')
        if mesh is None:continue
        package=mesh.get_path_name().split('.')[0]
        if not package.startswith('/Game/'):
            raise ValueError('Mount source must be a project visual asset')
        path=Path(r'D:\MarineSat_Unreal\Projects\MarineSatVisualizer\Content')/(package[6:]+'.uasset')
        hashes={}
        for suffix in ('.uasset','.uexp','.ubulk'):
            part=path.with_suffix(suffix)
            if part.exists():
                with part.open('rb') as stream:hashes[suffix]=hashlib.file_digest(stream,'sha256').hexdigest()
        if '.uasset' not in hashes:raise ValueError('Mount source asset bytes unavailable')
        assets.append(dict(package=package,sha256=hashes))
    if not assets:raise ValueError('Mount source static mesh missing')
    signature['assets']=assets
    return signature


def reviewed_mount(u,vessel_backend,identity):
    """Small verified lookup during replay; expensive BVH work is audit-only."""
    path=resource_root()/'assets/visual-mount-adapters.json'
    if not path.exists():raise RuntimeError('Reviewed visual mount data unavailable; run scene audit')
    data=json.loads(path.read_text(encoding='utf-8'))['mounts'][identity]
    label,_xy=SITES[identity]
    actor=next(a for a in vessel_backend.groups[identity] if a.get_actor_label()==label)
    if data.get('source_signature')!=source_signature(u,actor):
        raise RuntimeError('Visual mount source changed; reviewed geometry adapter is stale')
    return data


def surface_adapter(identity, xy, heights, source):
    if len(heights) != 9 or any(v is None or not math.isfinite(v) for v in heights):
        raise ValueError('Mount footprint is not fully supported by vessel geometry')
    # Fit the actual surface plane over the 154 cm plate rather than hovering
    # a level plate above a sloping deck. Samples are ordered X then Y.
    a=(sum(heights[6:9])-sum(heights[:3]))/(6*77.)
    b=(sum(heights[i] for i in (2,5,8))-sum(heights[i] for i in (0,3,6)))/(6*77.)
    z=sum(heights)/9
    residual=max(abs(h-(z+a*dx+b*dy)) for h,(dx,dy) in zip(heights,
        [(x,y) for x in (-77.,0.,77.) for y in (-77.,0.,77.)]))
    if residual > .05 or math.degrees(math.atan(math.hypot(a,b))) > 10:
        raise ValueError('Mount footprint crosses non-planar geometry; select a reviewed deck site')
    pitch=math.atan(a);roll=math.atan(-b*math.cos(pitch))
    return dict(asset_id=identity, translation_cm=[float(xy[0]),float(xy[1]),z],
                rotation_deg=[math.degrees(pitch),0.,math.degrees(roll)], coordinate_space='VESSEL_VISUAL_ROOT_LOCAL',
                classification='VISUAL_ONLY', source=source, surface_samples_cm=list(heights),
                maximum_contact_gap_cm=residual, physically_validated=False)


def derive_mount(u, vessel_backend, identity):
    """Read a temporary mesh copy, query nine footprint points, release the copy.

    No collision flags, source meshes/materials, physics, or saved level changed.
    Called only once per selected vessel, not on every replay tick.
    """
    label, selected_xy = SITES[identity]
    parent = vessel_backend.roots[identity]
    actor = next(a for a in vessel_backend.groups[identity] if a.get_actor_label() == label)
    frame = parent.get_actor_transform()
    center, extent = actor.get_actor_bounds(False)
    local = lambda point: u.MathLibrary.inverse_transform_location(frame, point)
    c = local(center)
    xy = (c.x,c.y) if selected_xy is None else selected_xy
    # Plate footprint is from antenna_geometry's 154 x 154 cm load-spreading plate.
    shifts=[(0.,0.)] if selected_xy is None else sorted(
        [(dx*77.,dy*77.) for dx in range(-4,5) for dy in range(-4,5)],
        key=lambda p:(p[0]*p[0]+p[1]*p[1],p))
    centers=[(xy[0]+dx,xy[1]+dy) for dx,dy in shifts]
    probes=[(x+dx,y+dy) for x,y in centers for dx in (-77.,0.,77.) for dy in (-77.,0.,77.)]
    corners = [local(u.Vector(center.x+sx*extent.x,center.y+sy*extent.y,center.z+sz*extent.z))
               for sx in (-1,1) for sy in (-1,1) for sz in (-1,1)]
    ray_top = max(v.z for v in corners)+1.0
    hits = [None]*len(probes)
    for component in actor.get_components_by_class(u.PrimitiveComponent):
        if not isinstance(component,(u.StaticMeshComponent,u.DynamicMeshComponent)):
            continue
        mesh = u.DynamicMesh()
        _mesh, _world, outcome = u.GeometryScript_SceneUtils.copy_mesh_from_component(
            component,mesh,u.GeometryScriptCopyMeshFromComponentOptions(),True)
        if outcome != u.GeometryScriptOutcomePins.SUCCESS:
            raise RuntimeError('Cannot read mount surface from '+component.get_path_name())
        u.GeometryScript_MeshTransforms.transform_mesh(mesh,frame.inverse())
        _mesh,bvh = u.GeometryScript_MeshSpatial.build_bvh_for_mesh(mesh)
        for i,(x,y) in enumerate(probes):
            _mesh,hit,_outcome = u.GeometryScript_MeshSpatial.find_nearest_ray_intersection_with_mesh(
                mesh,bvh,u.Vector(x,y,ray_top),u.Vector(0,0,-1),u.GeometryScriptSpatialQueryOptions())
            if hit.hit:
                z=float(hit.hit_position.z)
                hits[i]=z if hits[i] is None else max(hits[i],z)
    source=dict(actor=label,actor_path=actor.get_path_name(),parent=parent.get_actor_label(),
        method='NINE_POINT_RENDER_MESH_RAY_INTERSECTION',footprint_cm=[154.,154.],
        requested_xy_cm=list(xy),search_radius_each_axis_cm=308. if selected_xy else 0.,
        site='bridge roof center' if selected_xy is None else 'nearest supported footprint to retained visual XY')
    for i,center in enumerate(centers):
        try:
            result=surface_adapter(identity,center,hits[i*9:(i+1)*9],source)
            result['source']['candidate_index']=i
            result['source_signature']=source_signature(u,actor)
            return result
        except ValueError:
            continue
    raise ValueError('No supported planar footprint near selected site; center samples='+str(hits[:9]))
