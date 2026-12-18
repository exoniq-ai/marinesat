"""Selectable generic service housings on the production antenna. Presentation only."""
import numpy as np
from marine_sat_sim.components.catalog import assembly_for
from marine_sat_sim.visualization.component_identity import generic_variant

# Visual service locations relative to ANTENNA_MOUNT_01, Qt Y-up metres.
# They never change the physical mount, inertia or IMU installation.
from .engineering_bench import ORIGINS,local_offset
from .attachments import qt_scale,seat_origin,fastener_offsets,derived_seat,ROTATING
LOCATIONS = {role:tuple(local_offset(role)) for role in ORIGINS}


def component_nodes(project, mount, azimuth, elevation):
    return assembly_nodes(assembly_for(project), {c.type:c.id for c in project.graph.components}, mount, azimuth)


def assembly_nodes(assembly, types, mount, azimuth=0.):
    """Instance-derived nodes. Each origin is solved from the installed variant's
    semantic MOUNT_INTERFACE on its fixed seat (attachments.py), never from a
    per-model world coordinate."""
    from marine_sat_sim.application.scene import quaternion
    c,s=np.cos(azimuth),np.sin(azimuth)
    rotation=np.array([[c,0,-s],[0,1,0],[s,0,c]])
    nodes=[]
    for kind in LOCATIONS:
        if kind not in types:continue
        instance=assembly.instances[types[kind]];d=assembly.definitions[instance.definition_id]
        variant=generic_variant(d.id)
        relative=qt_scale(kind,variant['scale'])*(np.array(d.visual.display_size_m)[[0,2,1]]/.25)
        size=relative*.0025
        seat_design=derived_seat(kind,instance.installation)
        seat=seat_origin(kind,relative,seat_design)
        rotating=kind in ROTATING
        nodes.append(dict(instanceId=instance.id,definitionId=d.id,kind=kind,label=d.name,
            manufacturer=d.manufacturer or 'UNKNOWN',model=d.model_number or d.name,
            position=(np.asarray(mount)+(rotation@seat if rotating else seat)).tolist(),rotation=quaternion(rotation if rotating else np.eye(3)),
            size=[float(v) for v in size],color=d.visual.color,seat_local=[float(v) for v in seat],seat_design=[float(v) for v in seat_design],
            fastener_offsets=fastener_offsets(kind,relative),
            isMotor=d.visual.template=='motor',shape='#Cylinder' if kind in ('gearbox','encoder') else '#Cube',
            visual_status='GENERIC service housing; semantic mount/connector/shaft anchors; not physical installation'))
    return nodes


def rotate_assembly_nodes(nodes, mount, azimuth):
    """Fast per-frame update of NORMAL-mode nodes for a new antenna azimuth.

    Exactly the assembly_nodes/offset_nodes(NORMAL) placement (position = mount + Rz(az)
    seat for AZ-stage roles, zero service delta) without re-deriving the static fields.
    Only valid when no service sequence, candidate or exploded offset is active."""
    from marine_sat_sim.application.scene import quaternion
    c, s = np.cos(azimuth), np.sin(azimuth)
    rotation = np.array([[c, 0, -s], [0, 1, 0], [s, 0, c]]); q = quaternion(rotation)
    mount = np.asarray(mount, float); result = []
    for node in nodes:
        if node.get('kind') in ROTATING and node.get('seat_local') is not None:
            node = dict(node); position = (mount + rotation@np.asarray(node['seat_local'], float)).tolist()
            node['position'] = position; node['service_origin'] = list(position); node['rotation'] = q
        result.append(node)
    return result
