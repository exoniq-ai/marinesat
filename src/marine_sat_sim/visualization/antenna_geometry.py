"""Original maritime VSAT visual geometry, no scientific inputs.

UNITS: DESIGN UNITS, not centimetres. 1 design unit is rendered as engineering_bench.SCALE
metres = 6 mm (dish diameter 210 units = 1.26 m, radome diameter 348 units = 2.09 m).
Historical ``*_cm`` names (rotating_clearance_cm, worst_cm, TOLERANCE_CM) mean design units.

Meshes are batched by moving stage/material. Hardware remains separately named
in the inventory; no hundreds of per-bolt actors and no per-frame reconstruction.
No external CAD, OEM specifications, mass, inertia or RF data are implied.
"""
import math
from collections import defaultdict

TAU = 2*math.pi
PIVOT_Z = 205.
RADIUS = 105.
FOCAL = 75.
RADOME_RADIUS = 174.

# Parent, relative translation. All geometry is expressed in its group's frame.
HIERARCHY = {
    'ANTENNA_MOUNT_ROOT': (None, (0, 0, 0)),
    'PEDESTAL_BASE': ('ANTENNA_MOUNT_ROOT', (0, 0, 0)),
    'AZIMUTH_STAGE': ('PEDESTAL_BASE', (0, 0, 0)),
    'AZ_BEARING_HOUSING': ('AZIMUTH_STAGE', (0, 0, 0)),
    'AZ_DRIVE_HOUSING': ('AZIMUTH_STAGE', (0, 0, 0)),
    'ROTATING_PLATFORM': ('AZIMUTH_STAGE', (0, 0, 0)),
    'ELEVATION_SUPPORT': ('AZIMUTH_STAGE', (0, 0, 0)),
    'ELEVATION_STAGE': ('ELEVATION_SUPPORT', (0, 0, PIVOT_Z)),
    'DISH_BACK_STRUCTURE': ('ELEVATION_STAGE', (0, 0, 0)),
    'PARABOLIC_REFLECTOR': ('ELEVATION_STAGE', (0, 0, 0)),
    'FEED_SUPPORT': ('ELEVATION_STAGE', (0, 0, 0)),
    'FEED_HORN': ('ELEVATION_STAGE', (0, 0, 0)),
    'RF_ELECTRONICS': ('ELEVATION_STAGE', (0, 0, 0)),
    'STATIC_ELECTRONICS': ('ANTENNA_MOUNT_ROOT', (0, 0, 0)),
    'CABLE_GUIDES': ('ANTENNA_MOUNT_ROOT', (0, 0, 0)),
    'DECK_MOUNT': ('ANTENNA_MOUNT_ROOT', (0, 0, 0)),
    'RADOME': ('ANTENNA_MOUNT_ROOT', (0, 0, 0)),
}

# linear base colour, metallic, roughness, detail amount, normal scale.
# Detail is presentation microtexture only. No scientific surface property.
MATERIALS = {
    'MarinePaint': ((.48, .50, .47), .12, .50, .85, .10),
    'Reflector': ((.78, .76, .70), .02, .46, .40, .05),
    'PowderCoat': ((.24, .27, .29), .18, .55, .70, .08),
    'DriveHousing': ((.30, .31, .32), .16, .64, .60, .06),
    'Stainless': ((.52, .54, .56), .78, .38, .25, .04),
    'Fasteners': ((.42, .44, .46), .74, .42, .30, .05),
    'Rubber': ((.09, .092, .095), .0, .90, .40, .03),
    'RFMatte': ((.20, .21, .22), .18, .62, .40, .05),
    'Radome': ((.80, .78, .73), .0, 1.0, .12, .012),
    'SafetyStop': ((.55, .32, .04), .05, .58, .20, .03),
}


def sub(a, b): return tuple(x-y for x, y in zip(a, b))
def add(a, b): return tuple(x+y for x, y in zip(a, b))
def mul(a, k): return tuple(x*k for x in a)
def cross(a, b): return (a[1]*b[2]-a[2]*b[1], a[2]*b[0]-a[0]*b[2], a[0]*b[1]-a[1]*b[0])
def unit(a):
    n = math.sqrt(sum(x*x for x in a))
    return tuple(x/max(n, 1e-12) for x in a)


class Mesh:
    def __init__(self):
        self.vertices, self.normals, self.triangles = [], [], []

    def face(self, points, normals=None):
        offset = len(self.vertices)
        self.vertices.extend(points)
        if normals:
            self.normals.extend(normals)
        else:                       # the flat normal only when no normals are given (G-059: it was computed and dropped per face)
            normal = unit(cross(sub(points[1], points[0]), sub(points[2], points[0])))
            self.normals.extend([normal]*len(points))
        for i in range(1, len(points)-1):
            self.triangles.append((offset, offset+i, offset+i+1))

    def revolve(self, profile, origin=(0, 0, 0), axis=(0, 0, 1), segments=64):
        """Closed r/axial profile; smooth circumferential, crisp bevel transitions."""
        w = unit(axis)
        u = unit(cross((0, 1, 0) if abs(w[1])<.9 else (1, 0, 0), w))
        v = cross(w, u)
        # G-059 (start-up time): the same expressions as before, each evaluated once per segment index / profile vertex
        # instead of once per quad corner (directions were rebuilt 2x per quad, ring points and normals 4x). Identical
        # floats, identical vertex / normal / triangle order: the mesh is unchanged (digest in gui_acceptance/startup_perf).
        directions = [add(mul(u, math.cos(TAU*j/segments)), mul(v, math.sin(TAU*j/segments))) for j in range(segments+1)]
        for (r0, z0), (r1, z1) in zip(profile, profile[1:]):
            if abs(r0-r1)+abs(z0-z1)<1e-10: continue
            wz0, wz1 = mul(w, z0), mul(w, z1)
            ring0 = [add(origin, add(mul(d, r0), wz0)) for d in directions]
            ring1 = [add(origin, add(mul(d, r1), wz1)) for d in directions]
            dz, wr = z1-z0, mul(w, -(r1-r0))
            ns = [unit(add(mul(d, dz), wr)) for d in directions]
            for k in range(segments):
                self.face([ring0[k], ring0[k+1], ring1[k+1], ring1[k]], [ns[k], ns[k+1], ns[k+1], ns[k]])

    def box(self, center, size, bevel=1.):
        """Eight-sided chamfered enclosure with bevelled top and bottom edges."""
        x,y,z = (s/2 for s in size)
        b = min(bevel, x*.35, y*.35, z*.35)
        polygon = [(-x+b,-y), (x-b,-y), (x,-y+b), (x,y-b), (x-b,y), (-x+b,y), (-x,y-b), (-x,-y+b)]
        rings = []
        for height, inset in ((-z,b),(-z+b,0),(z-b,0),(z,b)):
            rings.append([add(center, (a*(1-inset/x),c*(1-inset/y),height)) for a,c in polygon])
        self.face(list(reversed(rings[0])))
        for low, high in zip(rings, rings[1:]):
            for i in range(8): self.face([low[i],low[(i+1)%8],high[(i+1)%8],high[i]])
        self.face(rings[-1])

    def tube(self, points, radius, segments=10):
        # Stable parallel frame on typical planar service loops. Each span is
        # joined with a shared ring, never separate floating cable cylinders.
        rings, normals = [], []
        for i,p in enumerate(points):
            w = unit(sub(points[min(i+1,len(points)-1)], points[max(0,i-1)]))
            u = unit(cross((0,0,1) if abs(w[2])<.9 else (0,1,0),w));v=cross(w,u)
            ns = [add(mul(u,math.cos(TAU*k/segments)),mul(v,math.sin(TAU*k/segments))) for k in range(segments)]
            rings.append([add(p,mul(n,radius)) for n in ns]);normals.append(ns)
        for i in range(len(rings)-1):
            for k in range(segments):
                j=(k+1)%segments
                self.face([rings[i][k],rings[i][j],rings[i+1][j],rings[i+1][k]],
                          [normals[i][k],normals[i][j],normals[i+1][j],normals[i+1][k]])
        self.face(list(reversed(rings[0])));self.face(rings[-1])

    def smooth(self):
        """Average normals of coincident vertices. Presentation only."""
        groups = {}
        for index, vertex in enumerate(self.vertices):
            key = tuple(round(v, 2) for v in vertex)
            groups.setdefault(key, []).append(index)
        averaged = list(self.normals)
        for indices in groups.values():
            total = [0., 0., 0.]
            for index in indices:
                total = [total[i] + self.normals[index][i] for i in range(3)]
            normal = unit(total)
            for index in indices:
                averaged[index] = normal
        self.normals = averaged


class Assembly:
    def __init__(self,component_parts=False):
        self.meshes = defaultdict(Mesh)
        self.component_parts=component_parts
        self.components=defaultdict(Mesh)
        self.inventory = []

    def part(self, group, material, name, method, *args, **kwargs):
        from .component_identity import PART_ROLES
        role=PART_ROLES.get(name) if self.component_parts else None
        mesh = self.components[role,group,material] if role else self.meshes[group,material]
        before = len(mesh.triangles); first = len(mesh.vertices)
        getattr(mesh,method)(*args,**kwargs)
        added = mesh.vertices[first:]
        # Per-part bounding box in the mount-root frame (group offsets folded in) for the
        # mechanical mounting audit (mount_audit.py). Presentation geometry only.
        offset = (0., 0., 0.); g = group
        while g is not None:
            parent, shift = HIERARCHY[g]; offset = add(offset, shift); g = parent
        lo = tuple(min(v[i] for v in added)+offset[i] for i in range(3)) if added else None
        hi = tuple(max(v[i] for v in added)+offset[i] for i in range(3)) if added else None
        entry = dict(name=name,group=group,material=material,method=method,
                     triangles=len(mesh.triangles)-before,bbox_lo=lo,bbox_hi=hi,
                     # role != None: the part was routed to the replaceable-component meshes and is
                     # NOT part of the rendered fixed structure (mount_audit.rendered_inventory).
                     role=role)
        if method == 'revolve':
            # Exact solid of revolution for the mounting audit: root-frame origin, unit axis
            # and the closed (r, axial) profile. Lets mount_audit test cylinder/annulus faces
            # and radial fits instead of bounding boxes (design units, 1 unit = 6 mm visual).
            profile = args[0]; origin = args[1] if len(args) > 1 else kwargs.get('origin', (0, 0, 0))
            axis = args[2] if len(args) > 2 else kwargs.get('axis', (0, 0, 1))
            entry['revolve'] = dict(origin=add(tuple(float(c) for c in origin), offset), axis=unit(axis),
                                    profile=[(float(r), float(z)) for r, z in profile])
        elif method == 'tube':
            # Exact capsule chain (root-frame polyline + radius) for the same audit.
            entry['tube'] = dict(points=[add(tuple(float(c) for c in p), offset) for p in args[0]], radius=float(args[1]))
        self.inventory.append(entry)

    def ring(self, group, material, name, radius, bottom, top, inner=0., origin=(0,0,0), axis=(0,0,1), segments=64):
        b=min(1.2,(top-bottom)/4,(radius-inner)/4)
        self.part(group,material,name,'revolve',[(inner,bottom),(radius-b,bottom),(radius,bottom+b),
            (radius,top-b),(radius-b,top),(inner,top),(inner,bottom)],origin,axis,segments)
        # Unbevelled annulus (inner, outer, bottom, top) along the axis: the exact mating solid.
        self.inventory[-1]['ring'] = (float(inner), float(radius), float(bottom), float(top))

    def bolt(self, group, name, origin, axis=(0,0,1), radius=1.3):
        self.ring(group,'Fasteners',name+' washer',radius*1.45,0,.45,origin=origin,axis=axis,segments=16)
        self.inventory[-1]['bolt'] = dict(origin=self.inventory[-1]['revolve']['origin'], axis=unit(axis), radius=float(radius))
        self.ring(group,'Stainless',name+' hex',radius,.45,1.7,origin=origin,axis=axis,segments=6)
        self.inventory[-1]['bolt'] = dict(origin=self.inventory[-1]['revolve']['origin'], axis=unit(axis), radius=float(radius))

    def box(self, group, material, name, center, size, bevel=1.):
        self.part(group,material,name,'box',center,size,bevel)

    def tube(self, group, material, name, points, radius, segments=10):
        self.part(group,material,name,'tube',points,radius,segments)


# Semantic mechanical interfaces of fixed (non-replaceable) equipment, group-local design
# units (1 unit = 6 mm on screen). The representative mount is GENERATED from these anchors by fixture_mount();
# no world-coordinate patch and no part-specific offset hack. REPRESENTATIVE ENGINEERING
# GEOMETRY — not OEM CAD.
FIXTURE_MOUNTS = {
    'Rear RF electronics': dict(
        group='RF_ELECTRONICS',
        component_center=(-31., 0., -46.), component_size=(23., 47., 28.),
        MOUNT_INTERFACE=((-31., 0., -32.), (0., 0., 1.)),          # enclosure top face, outward normal
        MOUNT_NORMAL=(0., 0., 1.),
        SUPPORT_INTERFACE=((-20., 0., -8.5), (0., 0., -1.)),       # rear torque beam underside (beam z -8.5..8.5)
        SUPPORT_PART='Rear torque beam', SUPPORT_SIZE=(36., 44., 4.),
        STRUCTURAL_AXIS=(0., 0., 1.),
        UPRIGHTS=[(-31., -20.), (-31., 20.)], UPRIGHT_SIZE=(8., 4.), FOOT_SIZE=(16., 9., 2.),
        # foot bolts either side of the upright footprint (x -35..-27): heads in the open
        FASTENER_POINTS=[(-37.5, -20., -30.), (-24.5, -20., -30.), (-37.5, 20., -30.), (-24.5, 20., -30.)],
        # plate bolts on the plate's rear half (x < -26); the forward half of the plate is let
        # into the cast back hub (r27, x -24..-5), where a bolt head would be invisible
        SUPPORT_FASTENERS=[(-35., -17., -12.5), (-35., 17., -12.5), (-28., -17., -12.5), (-28., 17., -12.5)],
        ELECTRICAL_CONNECTOR=[(-23., 18., -44.), (-36., -18., -46.)],   # coax entry, service-loop exit
        SERVICE_EXTRACTION_AXIS=(-1., 0., 0.),
        load_path=('Rear RF electronics', 'RF bracket foot', 'RF bracket upright', 'RF support plate', 'Rear torque beam', 'DISH_BACK_STRUCTURE')),
}


# Semantic AZ gearbox adapter (fixed, AZ stage, group ROTATING_PLATFORM). GENERATED per installed
# gearbox variant from its MOUNT_INTERFACE top flange (gearbox local ring r12.5, z 15..19; the
# flange top face is the MOUNT_INTERFACE on SEATS['gearbox'] z=99): a pilot ring whose bore takes
# the flange (radial fit, elliptical for a non-uniform variant scale) and whose top face is bolted
# to the underside of the fixed 'AZ motor saddle' (annulus r8.7..16, z 99..101). It bridges the
# saddle bore for gearboxes whose flange is smaller than the bore (e.g. a 0.6-scale real gearbox).
# Not in structure(): the GUI regenerates this mesh when the installed gearbox changes
# (gearbox_adapter_mesh); the screws (fixed) are in build_assembly.
GEARBOX_ADAPTER = dict(
    name='AZ gearbox adapter ring', axis_point=(-50., 17.), top=99., outer=13., height=1.5,
    flange_radius=12.5, flange_height=4., screw_radius=.5,
    FASTENER_POINTS=[(-50.+15.1*math.cos(math.radians(a)), 17.+15.1*math.sin(math.radians(a))) for a in (45, 135, 225, 315)])


def design_scale(qt_scale):
    """Relative scale per DESIGN axis (x, y, z) from a mount-frame Qt scale (QT: design (x,y,z) ->
    Qt (x, z, -y))."""
    s = (1., 1., 1.) if qt_scale is None else tuple(float(v) for v in qt_scale)
    return (s[0], s[2], s[1])


def gearbox_adapter(qt_scale=None):
    """Adapter ring dimensions (design units) for an installed gearbox of rendered Qt scale
    ``qt_scale`` (attachments.scale_of(node); None = default)."""
    g = GEARBOX_ADAPTER; dx, dy, dz = design_scale(qt_scale)
    ix, iy = g['flange_radius']*dx, g['flange_radius']*dy
    inner = max(ix, iy)
    outer = max(g['outer'], inner + .75)
    height = min(g['height'], g['flange_height']*dz)
    return dict(name=g['name'], center=g['axis_point'], inner_x=ix, inner_y=iy, inner=inner, outer=outer,
                bottom=g['top']-height, top=g['top'], fastener_points=list(g['FASTENER_POINTS']))


def gearbox_adapter_mesh(qt_scale=None, segments=64):
    """Mesh (design units, mount frame, AZ stage) of the generated adapter. Fixed topology for every
    variant (the GUI reassigns vertices only). Presentation geometry."""
    d = gearbox_adapter(qt_scale); cx, cy = d['center']; m = Mesh()
    for k in range(segments):
        t0, t1 = TAU*k/segments, TAU*(k+1)/segments
        i0 = [(cx+d['inner_x']*math.cos(t), cy+d['inner_y']*math.sin(t)) for t in (t0, t1)]
        o0 = [(cx+d['outer']*math.cos(t), cy+d['outer']*math.sin(t)) for t in (t0, t1)]
        lo, hi = d['bottom'], d['top']
        m.face([(*i0[0], hi), (*o0[0], hi), (*o0[1], hi), (*i0[1], hi)])            # top (on the saddle)
        m.face([(*i0[1], lo), (*o0[1], lo), (*o0[0], lo), (*i0[0], lo)])            # bottom
        m.face([(*o0[0], lo), (*o0[1], lo), (*o0[1], hi), (*o0[0], hi)])            # outer wall
        m.face([(*i0[1], lo), (*i0[0], lo), (*i0[0], hi), (*i0[1], hi)])            # bore (pilot on the flange)
    return m


def fixture_mount(a, group, name):
    """Representative hanger mount generated from the fixture's semantic anchors:
    support plate on the structural support plane, uprights down to the component
    MOUNT_INTERFACE, bracket feet with fasteners. Contact gaps are zero by construction."""
    f = FIXTURE_MOUNTS[name]
    (mx, my, mz), mn = f['MOUNT_INTERFACE']
    (sx, sy, sz), sn = f['SUPPORT_INTERFACE']
    pw, pd, pt = f['SUPPORT_SIZE']
    plate_z = sz+sn[2]*pt/2                                      # plate centred just below the beam
    a.box(group, 'PowderCoat', 'RF support plate', (sx, sy, plate_z), (pw, pd, pt), 1)
    for x, y, z in f['SUPPORT_FASTENERS']:
        a.bolt(group, 'RF support plate bolt', (x, y, z), (0, 0, -1), 1.0)
    plate_bottom = plate_z-pt/2
    uw, ud = f['UPRIGHT_SIZE']; fw, fd, ft = f['FOOT_SIZE']
    foot_top = mz+mn[2]*ft
    for ux, uy in f['UPRIGHTS']:
        a.box(group, 'PowderCoat', 'RF bracket foot', (ux, uy, (mz+foot_top)/2), (fw, fd, ft), .6)
        a.box(group, 'PowderCoat', 'RF bracket upright', (ux, uy, (foot_top+plate_bottom)/2), (uw, ud, plate_bottom-foot_top), .8)
    for x, y, z in f['FASTENER_POINTS']:
        a.bolt(group, 'RF bracket foot bolt', (x, y, z), (0, 0, 1), .9)


def build_assembly(component_parts=False, trunnion_radius=9.):
    a=Assembly(component_parts)
    # Permanent adapter/deck interface, stationary pedestal and access cabinet.
    a.box('DECK_MOUNT','PowderCoat','Deck load-spreading plate',(0,0,3),(154,154,6),3)
    a.ring('DECK_MOUNT','MarinePaint','Machined base flange',65,6,14,segments=96)
    for i in range(16):
        t=TAU*(i+.5)/16          # half-pitch offset keeps the IMU pad (structure()) clear of every head
        a.bolt('DECK_MOUNT',f'Foundation M visual bolt {i}',(58*math.cos(t),58*math.sin(t),14),radius=2.1)
    for x in (-66,66):
        for y in (-66,66):a.bolt('DECK_MOUNT','Deck anchor',(x,y,6),radius=2.5)
    a.part('PEDESTAL_BASE','MarinePaint','Cast tapered pedestal','revolve',
           [(0,14),(48,14),(49,18),(45,23),(40,57),(41,63),(0,63)],segments=96)
    a.ring('PEDESTAL_BASE','Rubber','Stationary bearing gasket',45,62,64,inner=36)
    a.ring('PEDESTAL_BASE','PowderCoat','Stationary lower race',48,64,72,inner=26)
    for sign in (-1,1):
        a.box('PEDESTAL_BASE','PowderCoat','Service panel gasket',(-40,sign*13,38),(3,21,27),1)
        a.box('PEDESTAL_BASE','MarinePaint','Service panel',(-42,sign*13,38),(2,19,25),1)
        for z in (29,47):a.bolt('PEDESTAL_BASE','Access captive screw',(-43,sign*13,z),(-1,0,0),.7)
    # Cabinet stands clear of the pedestal cone (r<=49 over z 18..46) so the service panels
    # at x -43..-41 are in the open, not swallowed by the cabinet; lid bolts on the lid face.
    a.box('STATIC_ELECTRONICS','PowderCoat','Controller cabinet',(-59,0,32),(20,45,28),2)
    a.box('STATIC_ELECTRONICS','MarinePaint','Gasketed controller lid',(-70,0,32),(3,42,25),1)
    # Cabinet bracket between the two service panels (|y|<3.5): cabinet inner face x=-49 to the
    # cone surface (r 44.9..42.5 over z 24..40), let into the casting at its lower end.
    a.box('STATIC_ELECTRONICS','PowderCoat','Controller cabinet bracket',(-45.75,0,32),(6.5,6,16),.6)
    for y in (-17,17):
        for z in (24,40):a.bolt('STATIC_ELECTRONICS','Controller lid bolt',(-71.5,y,z),(-1,0,0),.8)
    a.box('CABLE_GUIDES','DriveHousing','Deck junction box',(-61,-47,14),(25,20,16),1.5)
    a.tube('CABLE_GUIDES','Rubber','Deck service cable',[(-72,-47,12),(-75,-47,12),(-76,-30,12),(-64,-20,13),(-54,-20,20)],2.0)
    for y in (-40,-30):a.box('CABLE_GUIDES','Stainless','Deck cable clamp',(-76,y,9),(6,2,6),.4)   # seated on the deck plate top (z=6)
    # Rotary bearing and structural carrier. Rotary electrical transfer is
    # represented by a concentric enclosed slip-ring, not an impossible cable.
    # Slew bearing: the rotating inner race/housing (r<=31) run inside a STATIONARY external ring
    # gear on the lower race. The AZ gearbox pinion (r3 at radial 52.8, z 73..77 at default
    # scale) meets the gear (OD 50, top z=73) on its top face with 0.2 radial overlap. Sized for
    # EVERY installable gearbox variant (tests/test_master_mechanical): the largest generic
    # gearbox (axial 1.12, radial 1.18) brings its base plate down to z 72.7 and in to radial
    # 31.1, so gear top 73 / seal top 72.5 / rotating rings r31 keep it out of the structure
    # (<= 0.3 = inside the 0.6 contact tolerance). Drive stays in the open.
    a.ring('PEDESTAL_BASE','Stainless','AZ ring gear (representative)',50,72,73,inner=40)
    a.ring('AZ_BEARING_HOUSING','Stainless','Rotary race',31,72,77,inner=28)
    a.ring('PEDESTAL_BASE','Rubber','Dust seal',40,72,72.5,inner=31)        # at the stationary interface z=72
    a.ring('AZ_BEARING_HOUSING','MarinePaint','Upper slew housing',31,77,85,inner=25)
    a.ring('ROTATING_PLATFORM','PowderCoat','Rotary carrier flange',26,85,91,inner=0)
    a.box('ROTATING_PLATFORM','MarinePaint','Fork cross member',(0,0,96),(68,241,12),3)
    # Housing-to-flange bolts on the exposed housing top (z=85, r 28.5, annulus r26..31); previously buried
    # inside the solid carrier flange.
    for i in range(12):
        t=TAU*i/12
        a.bolt('AZ_BEARING_HOUSING','Slew cover bolt',(28.5*math.cos(t),28.5*math.sin(t),85),radius=1.2)
    # AZ drive bracket (fixed): two hanger straps clamp the gearbox base plate (y 2..32) face to
    # face, two arms tie the straps and the motor saddle ring to the fork cross member face
    # (x=-34). The saddle ring carries the motor flange rim; its bore clears the motor spigot
    # (r9) and the gearbox input stub (r5). The -x service extraction path stays open.
    for y in (-.5,34.5):
        a.box('ROTATING_PLATFORM','PowderCoat','AZ gearbox hanger strap',(-50,y,87),(20,5,20),.6)   # z 77..97, hangs from the arm underside
    for y in (.5,33.5):
        a.box('ROTATING_PLATFORM','PowderCoat','AZ drive bracket arm',(-47,y,99),(26,7,4),.6)
    a.ring('ROTATING_PLATFORM','Stainless','AZ motor saddle',16,0,2,inner=8.7,origin=(-50,17,99))   # r16 spans both arms (y 1..33); bore 8.7 = spigot pilot, keeps the 0.88-scale motor flange FACE-seated
    # Screws of the generated 'AZ gearbox adapter ring' (gearbox_adapter below): driven down through
    # the saddle into the adapter, heads on the saddle top (z=101) outside every motor flange (<=14.2).
    for x, y in GEARBOX_ADAPTER['FASTENER_POINTS']:
        a.bolt('ROTATING_PLATFORM','AZ gearbox adapter screw',(x,y,101),(0,0,1),GEARBOX_ADAPTER['screw_radius'])
    a.box('AZ_DRIVE_HOUSING','DriveHousing','AZ gearbox',(-50,17,86),(27,31,22),3)
    a.part('AZ_DRIVE_HOUSING','DriveHousing','AZ motor barrel','revolve',[(0,0),(10,0),(11,3),(11,27),(8,31),(0,31)],(-50,17,101))
    for z in (107,112,117,122):a.ring('AZ_DRIVE_HOUSING','PowderCoat','AZ motor cooling band',11.5,z,z+1.3,inner=11,origin=(-50,17,0))   # bands fitted on the r11 barrel
    a.box('AZ_DRIVE_HOUSING','RFMatte','AZ encoder connector',(-50,17,136),(14,13,9),1)
    # Index sensor and encoder boss stand on the STATIONARY ring gear and face the rotating
    # housing: they belong to the pedestal, not to the stage they sense.
    a.box('PEDESTAL_BASE','SafetyStop','AZ index sensor bracket',(40,20,77),(6,6,8),1)
    a.tube('AZ_DRIVE_HOUSING','Rubber','AZ motor lead',[(-50,17,139),(-61,17,144),(-69,0,134),(-66,-20,101),(-30,-25,95)],1.4)
    # Fork sides sit outside the entire swept dish aperture, leaving clearance.
    for sign in (-1,1):
        y=sign*119
        a.box('ELEVATION_SUPPORT','MarinePaint','Yoke foot',(0,y,106),(55,25,18),3)
        a.box('ELEVATION_SUPPORT','MarinePaint','Fork upright',(-4,y,153),(34,18,94),4)
        a.ring('ELEVATION_SUPPORT','MarinePaint','EL bearing boss',25,0,18,origin=(0,sign*110,PIVOT_Z),axis=(0,sign,0))
        a.ring('ELEVATION_SUPPORT','Stainless','EL bearing seal',17,18,20,inner=10,origin=(0,sign*110,PIVOT_Z),axis=(0,sign,0))
        a.ring('ELEVATION_SUPPORT','DriveHousing','EL bearing cap',13,20,22,origin=(0,sign*110,PIVOT_Z),axis=(0,sign,0))
        for k in range(8):
            t=TAU*k/8
            a.bolt('ELEVATION_SUPPORT','EL flange bolt',(20*math.cos(t),sign*128,PIVOT_Z+20*math.sin(t)),(0,sign,0),1.1)   # washer on the boss face y=±128
        a.tube('ELEVATION_SUPPORT','PowderCoat','Triangulated fork brace',[(-27,sign*92,98),(-25,y,156),(-11,y,185)],5,6)
        for x in (-25,24):a.bolt('ELEVATION_SUPPORT','Fork foot fixing',(x,y,115),radius=1.5)   # outside the upright footprint (x -21..13)
        # Travel stops on the bearing-boss inner face (|y|=110): the EL stop lug on the torque
        # beam end rests on the upper pad at EL 0 (lug top z=+8.5) and against the lower pad's
        # -x face at EL 90 (lug +x face at x=+8.5); neither pad lies in the lug's sweep.
        a.box('ELEVATION_SUPPORT','SafetyStop','Travel stop pad',(-15,sign*106.25,PIVOT_Z+12),(9,7.5,7),1)
        a.box('ELEVATION_SUPPORT','SafetyStop','Travel stop pad',(12,sign*106.25,PIVOT_Z-15),(7,7.5,9),1)
    # EL encoder (representative, not replaceable): coaxial on the +y EL bearing cap face (y=132),
    # opposite the reducer. The shaft coupling to the trunnion inside the cap is not modelled.
    a.ring('ELEVATION_SUPPORT','DriveHousing','EL encoder (representative, not replaceable)',6.5,22,30,origin=(0,110,PIVOT_Z),axis=(0,1,0),segments=32)
    a.box('ELEVATION_SUPPORT','DriveHousing','EL reduction housing',(0,-143,PIVOT_Z),(49,26,48),5)
    a.box('ELEVATION_SUPPORT','PowderCoat','EL service cover',(0,-158,PIVOT_Z),(40,4,39),2)
    for x in (-14,14):
        for z in (-14,14):a.bolt('ELEVATION_SUPPORT','Gear cover bolt',(x,-160,PIVOT_Z+z),(0,-1,0),1)   # cover face y=-160
    # Adapter flange (x -26..-31) with a bore for the motor spigot (r9): the replaceable motor's
    # flange face seats on it at x=-31 (attachments SEATS['el_motor']).
    a.ring('ELEVATION_SUPPORT','Stainless','EL motor flange',12,0,5,inner=9.2,origin=(-26,-141,PIVOT_Z),axis=(-1,0,0))
    # Adapter spigot/collar (r11, covering the flange annulus 9.2..12 face to face at x=-26) let
    # into the reducer housing side: the housing is a cylinder r23 about the EL axis (x=-23 on
    # the motor axis, -20.2 at the collar rim), the collar runs to x=-20. Bore 3.5 passes the
    # motor shaft (r3) = the EL_REDUCER_INPUT coupling zone (x -26..-23).
    a.ring('ELEVATION_SUPPORT','Stainless','EL motor flange spigot',11,0,6,inner=3.5,origin=(-20,-141,PIVOT_Z),axis=(-1,0,0))
    a.part('ELEVATION_SUPPORT','DriveHousing','EL servo motor','revolve',[(0,0),(11,0),(12,2),(12,29),(9,33),(0,33)],(-31,-141,PIVOT_Z),(-1,0,0),48)
    a.box('ELEVATION_SUPPORT','RFMatte','EL servo junction',(-47,-141,220),(17,14,12),1.5)
    # Loom runs down the outer face of the fork upright (x = -21) and is held by two
    # stand-off clamps bolted to that face (previously the clamps floated 33 units away in air).
    a.tube('ELEVATION_SUPPORT','Rubber','EL power loom',[(-47,-141,226),(-60,-141,229),(-71,-132,211),(-25,-121,172),(-25,-121,128),(-25,-50,99)],1.7)
    for z in (136,161):
        a.box('ELEVATION_SUPPORT','Stainless','Loom stand-off clamp',(-24.5,-121,z),(7,6,5),.6)
        a.bolt('ELEVATION_SUPPORT','Loom clamp screw',(-28.5,-121,z),(-1,0,0),.7)
    # Rotating trunnions and rear hub: pivot lies behind reflector vertex.
    for sign in (-1,1):
        a.ring('DISH_BACK_STRUCTURE','Stainless','Elevation trunnion',trunnion_radius,0,111,origin=(0,0,0),axis=(0,sign,0),segments=32)
    a.box('DISH_BACK_STRUCTURE','PowderCoat','Rear torque beam',(-15,0,0),(17,205,17),2)
    for sign in (-1,1):   # stop lugs on the beam ends meet the travel stop pads at EL 0 / 90
        a.box('DISH_BACK_STRUCTURE','PowderCoat','EL stop lug',(-15,sign*105.5,0),(17,6,17),1)
    a.ring('DISH_BACK_STRUCTURE','MarinePaint','Back hub',27,-24,-5,origin=(0,0,0),axis=(1,0,0))
    a.ring('DISH_BACK_STRUCTURE','Stainless','Hub plate',31,-26,-24,origin=(0,0,0),axis=(1,0,0))
    # Front is x = 8 + r^2/(4f). Back is offset 3 units; closed rim is thick.
    profile=[(RADIUS,8+RADIUS**2/(4*FOCAL))]
    profile += [(RADIUS*(1-i/32),8+(RADIUS*(1-i/32))**2/(4*FOCAL)) for i in range(1,33)]
    profile += [(RADIUS*i/32,5+(RADIUS*i/32)**2/(4*FOCAL)) for i in range(33)]
    profile += [(RADIUS,8+RADIUS**2/(4*FOCAL))]
    a.part('PARABOLIC_REFLECTOR','Reflector','Parabolic sandwich reflector','revolve',profile,(0,0,0),(1,0,0),128)
    rimx=8+RADIUS**2/(4*FOCAL)
    a.ring('PARABOLIC_REFLECTOR','MarinePaint','Rolled reinforced rim',107,rimx-3,rimx+1,inner=103,axis=(1,0,0),segments=128)
    for i in range(12):
        t=TAU*i/12
        points=[]
        for k in range(9):
            r=20+81*k/8
            # tube centre 2.9 (= tube radius) behind the reflector back x = 5 + r^2/4f: tangent
            points.append((2.1+r*r/(4*FOCAL),r*math.cos(t),r*math.sin(t)))
        a.tube('DISH_BACK_STRUCTURE','MarinePaint',f'Rear radial stiffener {i}',points,2.9,6)
        a.tube('DISH_BACK_STRUCTURE','PowderCoat','Hub load strut',[(-18,20*math.cos(t),20*math.sin(t)),points[0]],2.5,6)
        # on the exposed rear face of the rolled rim (x = rimx-3), clear of the stiffener end
        a.bolt('DISH_BACK_STRUCTURE','Rim retention',(rimx-3,105.5*math.cos(t),105.5*math.sin(t)),(-1,0,0),.9)
        a.bolt('DISH_BACK_STRUCTURE','Hub fastening',(-26,25*math.cos(t),25*math.sin(t)),(-1,0,0),1.2)   # hub plate face x=-26
    for r in (55,85):
        points=[(2.1+r*r/(4*FOCAL),r*math.cos(TAU*i/96),r*math.sin(TAU*i/96)) for i in range(97)]
        a.tube('DISH_BACK_STRUCTURE','MarinePaint','Rear circumferential stiffener',points,2,8)
    # Three supported arms terminate at the feed cradle behind its aperture.
    for i in range(3):
        t=TAU*i/3+math.pi/2
        y,z=100*math.cos(t),100*math.sin(t)
        a.box('FEED_SUPPORT','Stainless','Rim feed attachment',(rimx+2,y,z),(8,8,8),1)
        a.tube('FEED_SUPPORT','PowderCoat','Feed support spar',[(rimx+3,y,z),(85,y*.43,z*.43),(98,9*math.cos(t),9*math.sin(t))],2.2,12)
        a.bolt('FEED_SUPPORT','Feed bracket fixing',(rimx+6,y,z),(1,0,0),1)   # block face x=rimx+6
    a.ring('FEED_HORN','PowderCoat','Feed support cradle',14,96,100,inner=8,axis=(1,0,0))
    # Aperture x=83, facing -X towards reflector, at the visual focal point.
    # Horn body radius 8 through the cradle zone x 96..100 = cradle bore: the horn is carried
    # by the cradle (radial fit), not hung on the coax.
    a.part('FEED_HORN','RFMatte','Feed horn flare','revolve',[(10,83),(10.5,85),(8,96),(8,100),(5.5,101),(5.5,106),(0,106)],axis=(1,0,0),segments=64)
    a.ring('FEED_HORN','Stainless','Horn aperture lip',10.8,82.5,84,inner=9.2,axis=(1,0,0))
    a.ring('FEED_HORN','Rubber','Recessed feed aperture',9.2,84,84.5,axis=(1,0,0))
    a.box('RF_ELECTRONICS','RFMatte','Feed receiver',(112,0,0),(17,16,15),2)
    # Rear RF electronics enclosure hangs from the rear torque beam through a semantic
    # hanger mount (FIXTURE_MOUNTS['Rear RF electronics']): support plate under the beam,
    # two bracket uprights, bracket feet bolted to the enclosure top. Enclosure top sits
    # 1 unit clear of the hub plate rim (previously it clipped the rim and had no mount).
    rf = FIXTURE_MOUNTS['Rear RF electronics']; rc = rf['component_center']
    a.box('RF_ELECTRONICS','PowderCoat','Rear RF electronics',rc,rf['component_size'],2)
    for y in range(-20,21,5):a.box('RF_ELECTRONICS','RFMatte','RF cooling fin',(rc[0]-13,y,rc[2]),(5,2,24),.6)
    fixture_mount(a,'RF_ELECTRONICS','Rear RF electronics')
    a.tube('RF_ELECTRONICS','Rubber','Feed coax routed along spar',[(117,0,0),(119,12,5),(99,12,10),(86,43,0),(rimx+7,98,0),(rimx-5,100,-8),(16,50,-35),rf['ELECTRICAL_CONNECTOR'][0]],1.2)
    # Trunnion cable gland is on the invariant EL axis. Rotating cable end
    # terminates there; stationary loom begins there (no stretched fake cable).
    a.tube('RF_ELECTRONICS','Rubber','EL service loop',[rf['ELECTRICAL_CONNECTOR'][1],(-57,-47,-42),(-62,-78,-25),(-42,-105,-5),(0,-111,0)],1.7)
    a.ring('RF_ELECTRONICS','Stainless','EL rotary cable gland',5,0,5,origin=(0,-108,0),axis=(0,-1,0),segments=24)
    # Full opaque spherical enclosure with lower skirt at z=55. All az/el
    # rotating vertices fit inside the same sphere around the EL pivot.
    bottom=55.;theta0=math.acos((bottom-PIVOT_Z)/RADOME_RADIUS)
    shell=[(RADOME_RADIUS*math.sin(theta0*(1-i/128)),PIVOT_Z+RADOME_RADIUS*math.cos(theta0*(1-i/128))) for i in range(129)]
    a.part('RADOME','Radome','Opaque fiberglass radome','revolve',shell,segments=128)
    # Chord normals on a coarse revolve leave a latitude shading step.
    # The shell is a sphere about the elevation pivot, so the visual normal is radial.
    shell_mesh = a.meshes[('RADOME', 'Radome')]
    center = (0., 0., PIVOT_Z)
    shell_mesh.normals = [unit(sub(vertex, center)) for vertex in shell_mesh.vertices]
    skirt=shell[0][0]
    a.ring('RADOME','MarinePaint','Radome mounting skirt',skirt+3,49,57,inner=skirt-4,segments=128)
    a.ring('RADOME','Rubber','Radome skirt gasket',skirt+1,48,49.5,inner=skirt-4,segments=128)
    for i in range(20):
        t=TAU*i/20
        a.bolt('RADOME','Radome retaining bolt',((skirt-1)*math.cos(t),(skirt-1)*math.sin(t),57),radius=1.1)
    for (group, _material), mesh in a.meshes.items():
        if group == 'RADOME':
            mesh.smooth()
    return a


ROTATING_GROUPS = {
    'AZ_BEARING_HOUSING', 'AZ_DRIVE_HOUSING', 'ROTATING_PLATFORM', 'ELEVATION_SUPPORT',
    'DISH_BACK_STRUCTURE', 'PARABOLIC_REFLECTOR', 'FEED_SUPPORT', 'FEED_HORN', 'RF_ELECTRONICS',
}


def mount_origin(group):
    origin = [0., 0., 0.]
    while group:
        parent, loc = HIERARCHY[group]
        origin = [origin[i] + loc[i] for i in range(3)]
        group = parent
    return tuple(origin)


def rotating_clearance_cm(assembly=None):
    """Radius of moving hardware about the elevation pivot, DESIGN UNITS (name kept for
    compatibility; 1 unit = 6 mm). Visual check only."""
    assembly = assembly or build_assembly()
    pivot = (0., 0., PIVOT_Z)
    worst = 0.
    by_group = {}
    for (group, _material), mesh in assembly.meshes.items():
        if group not in ROTATING_GROUPS:
            continue
        origin = mount_origin(group)
        local = 0.
        for vertex in mesh.vertices:
            point = tuple(vertex[i] + origin[i] for i in range(3))
            radius = math.dist(point, pivot)
            local = max(local, radius)
            worst = max(worst, radius)
        by_group[group] = local
    return dict(worst_cm=worst, radome_radius_cm=RADOME_RADIUS, inside=worst < RADOME_RADIUS - 1., by_group=by_group)
