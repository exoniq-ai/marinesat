"""Project-original service hardware using the existing bevelled mesh vocabulary.

All dimensions below are illustrative DESIGN UNITS (1 unit = SCALE m = 6 mm on screen; they
are NOT centimetres), never plant parameters/OEM CAD. Geometry is generated once, batched
by material, and reused for every frame.
"""
from collections import defaultdict
import math
import numpy as np
from .antenna_geometry import Mesh, build_assembly, ROTATING_GROUPS, PIVOT_Z

SCALE=.006   # metres per design unit (6 mm). REPRESENTATIVE VISUAL scale, see antenna_geometry.
ORIGINS={'az_motor':(-50,17,101),'el_motor':(-31,-141,205),'gearbox':(-50,17,80),
         'encoder':(53,0,81),'imu':(49,-44,17),'current_sensor':(-61,-47,22)}
AXES={'az_motor':(0,0,1),'el_motor':(-1,0,0),'gearbox':(-1,0,0),
      'encoder':(1,0,0),'imu':(0,0,1),'current_sensor':(0,0,1)}
QT=np.array([[1,0,0],[0,0,1],[0,-1,0]],float)
PALETTE={'housing':('#394a54',.45,.48),'metal':('#acb5bc',.75,.32),
         'dark':('#1b232a',.12,.58),'rubber':('#13191d',.02,.82),'accent':('#b69555',.55,.44)}

def local_offset(role):return (QT@np.array(ORIGINS[role])*SCALE).tolist()
def extraction_axis(role):return tuple((QT@np.array(AXES[role])).tolist())

def hardware_rotation(role):
    axis=np.array((0,0,1) if role=='gearbox' else AXES[role],float)
    u=np.cross((1,0,0) if abs(axis[1])>.9 else (0,1,0),axis);u/=np.linalg.norm(u)
    return QT@np.column_stack((u,np.cross(axis,u),axis))

def fastener_layout(role):
    if role in ('az_motor','el_motor'):points=[(x,y,2.7) for x in (-7.7,7.7) for y in (-7.7,7.7)]
    elif role=='gearbox':points=[(-15.5,y,z) for y in (-7,7) for z in (3,13)]
    elif role=='encoder':points=[(5.4*math.cos(t*math.tau/3),5.4*math.sin(t*math.tau/3),1.7) for t in range(3)]
    else:points=[(x,y,2) for x in (-11,11) for y in (-4,4)]
    return (np.array(points)@hardware_rotation(role).T*SCALE).tolist()

def fastener_axis(role):return (-1.,0.,0.) if role=='gearbox' else tuple(hardware_rotation(role)[:,2].tolist())

def fastener_mesh():
    mesh=Mesh()
    mesh.revolve([(0,-.022),(.003,-.022),(.003,0),(0,0)],axis=(0,1,0),segments=20)
    mesh.revolve([(.0025,0),(.006,0),(.006,.006),(.0025,.006),(.0025,0)],axis=(0,1,0),segments=6)
    return mesh

def hardware(role):
    """Local Z is shaft/outward axis. Housing, lips and socket heads are real meshes."""
    m=defaultdict(Mesh)
    def ring(material,r,z0,z1,inner=0,segments=48,origin=(0,0,0)):
        b=min(.5,(z1-z0)/3,(r-inner)/3)
        m[material].revolve([(inner,z0),(r-b,z0),(r,z0+b),(r,z1-b),(r-b,z1),(inner,z1),(inner,z0)],origin,segments=segments)
    def bolt(x,y,z,r=.8,material='fastener'):
        ring(material,r*1.4,z,z+.25,origin=(x,y,0),segments=20)
        ring(material,r,z+.25,z+1.3,inner=r*.45,origin=(x,y,0),segments=6)
    if role in ('az_motor','el_motor'):
        ring('metal',12,0,3);ring('metal',9,-2,0);ring('metal',3,-8,-2)
        m['housing'].revolve([(0,3),(9.5,3),(10.5,5),(10.5,27),(9,30),(0,30)])
        for z in (6,10,14,18,22):ring('dark',10.8,z,z+.7,inner=9)
        ring('dark',9.4,28,31);ring('metal',8.4,31,32)
        for x in (-7.7,7.7):
            for y in (-7.7,7.7):bolt(x,y,2.7)
        m['dark'].box((0,-8,25),(8,8,8),1)
        m['metal'].revolve([(0,0),(2.4,0),(2.4,4),(0,4)],(0,-12,25),(0,-1,0),24)
        m['accent'].box((0,-10.55,16),(6,.25,5),.1)
    elif role=='gearbox':
        ring('metal',13,-3,0);ring('housing',14,0,15);ring('metal',12.5,15,19)
        ring('dark',13.5,2,3,inner=12);ring('dark',13,13,14,inner=11)
        ring('metal',5,19,23);ring('metal',3,-7,-3)
        m['metal'].revolve([(0,0),(11,0),(11,2),(0,2)],(-14,0,8),(-1,0,0),48)
        for y in (-7,7):
            for z in (3,13):m['fastener'].revolve([(.35,0),(.8,0),(.8,1),(.35,1),(.35,0)],(-15.5,y,z),(-1,0,0),6)
        m['housing'].box((0,0,-2),(32,30,5),1.5)
    elif role=='encoder':
        ring('metal',7.4,0,2);ring('housing',6.5,2,10);ring('dark',6.6,9,11)
        ring('metal',2,-5,0);ring('metal',5.8,10.6,11.5)
        for t in range(3):bolt(5.4*math.cos(t*math.tau/3),5.4*math.sin(t*math.tau/3),1.7,.6)
        ring('metal',1.9,11.5,15,origin=(0,0,0),segments=24)
        ring('dark',1.6,14,16,segments=24)
    else:
        m['housing'].box((0,0,5),(20,14,9),1.3)
        m['dark'].box((0,0,9.3),(18.7,12.7,.8),.4)
        m['metal'].box((0,0,10),(18,12,.8),.5)
        for x in (-11,11):
            m['metal'].box((x,0,1),(5,13,2),.7)
            for y in (-4,4):bolt(x,y,2,.65)
        for x in (-6,6):
            for y in (-4,4):bolt(x,y,10.4,.5,material='metal')
        # Receptacle only; the plug/boot belongs to the routed lead (attachments.py).
        m['metal'].revolve([(0,0),(2,0),(2,4),(0,4)],(0,-7,5),(0,-1,0),24)
        m['accent'].box((0,0,10.6),(1,8,.25),.1)
        m['accent'].face([(-2,2,10.8),(2,2,10.8),(0,5,10.8)])
    # Orient local Z to the installed interface; gearbox remains coaxial to AZ motor.
    rotation=hardware_rotation(role)
    result={}
    for material,mesh in m.items():
        result[material]=((np.array(mesh.vertices)@rotation.T*SCALE/.0025).tolist(),mesh.triangles,(np.array(mesh.normals)@rotation.T).tolist())
    return result

def structure():
    # The reflector back starts at x=5 design units. Keep the transverse shaft behind it.
    a=build_assembly(component_parts=True, trunnion_radius=4.5)
    # Existing movable motor/reducer proxies were separated by build_assembly.
    # Discard obsolete motor leads; new external service routing terminates at glands.
    # Keep structural flanges and the full reflector/yoke/feed hierarchy.
    a.meshes.pop(('AZ_DRIVE_HOUSING','Rubber'),None)
    a.meshes.pop(('ELEVATION_SUPPORT','Rubber'),None)
    a.ring('ELEVATION_SUPPORT','DriveHousing','Shared EL reducer housing',23,0,27,origin=(0,-130,205),axis=(0,-1,0))
    a.ring('ELEVATION_SUPPORT','Stainless','EL reducer machined cap',23.7,26,29,origin=(0,-130,205),axis=(0,-1,0))
    # Encoder boss on the STATIONARY ring gear top (z=73): the encoder (attachments: stage BASE)
    # does not co-rotate with the stage it is meant to sense; it is a radial read head facing the
    # rotating slew housing (r33.5). REPRESENTATIVE: the reading mechanism is not modelled. Its
    # radial (+x) axis is kept from the accepted seat; a coaxial AZ encoder would need a new
    # seat (NOT IMPLEMENTED). Bore r2.2 takes the encoder locating shaft (r2, ENCODER_BORE).
    a.ring('PEDESTAL_BASE','Stainless','Encoder instrument boss',6,0,6,inner=2.2,origin=(47,0,81),axis=(1,0,0))
    a.box('PEDESTAL_BASE','Stainless','Encoder boss foot',(47.5,0,74.5),(4,6,3),.5)   # cast foot: boss onto the gear top
    # IMU pad: 3-unit (18 mm) plate seated on the base flange top (z=14), outboard end carried by a leg
    # down to the deck plate (z=6); footprint clear of the (half-pitch) foundation bolt heads.
    a.box('DECK_MOUNT','Stainless','IMU instrument pad',(49,-44,15.5),(26,17,3),1)
    a.box('DECK_MOUNT','PowderCoat','IMU pad outboard leg',(59.5,-44,10),(5,17,8),.8)
    # Replaceable-component leads are NOT baked here. They are generated from each
    # installed instance's semantic ELECTRICAL_CONNECTOR anchor plus the fixed
    # supports below (visualization/attachments.py), so every variant stays mated.
    # The EL motor lead is carried by the two loom stand-off clamps bolted to the fork upright
    # face (build_assembly). The former 40-unit 'Loom clamp support' bars stuck 37 units into
    # air and were pierced by the generated lead; they are removed (D-12).
    return a
