"""Semantic attachment interfaces for replaceable service hardware. Presentation only.

Every replaceable component family carries named anchors in its OWN local hardware
frame (design units, local +Z = installed interface axis; see engineering_bench).
World/mount positions are always derived from the installed instance transform:

    mount_qt = seat_origin + diag(scale) @ (QT @ R_hardware @ local * SCALE)

so connectors, shafts, flanges and fasteners follow whichever variant is installed.
Fixed structure owns only the mating interfaces (seats, couplings, cable supports).
No contact, thread, torque, cable-flex or electrical model is implied; the cable is
a representative routed lead with service slack, not flexible-body physics.
"""
from __future__ import annotations
import math
import numpy as np

from .engineering_bench import QT, SCALE, ORIGINS, hardware_rotation

ROLES = ('az_motor', 'el_motor', 'gearbox', 'encoder', 'imu', 'current_sensor')
FAMILY = {'az_motor': 'motor', 'el_motor': 'motor', 'gearbox': 'gearbox',
          'encoder': 'encoder', 'imu': 'sensor', 'current_sensor': 'sensor'}
BASE_SIZE = .0025  # Catalog display size 0.25 -> BenchComponent scale for scale 1.

# Anchor = (local point, local unit direction). FASTENER_POINTS is a point list.
_MOTOR_BOLTS = [(x, y, 2.7) for x in (-7.7, 7.7) for y in (-7.7, 7.7)]
FAMILY_ANCHORS = {
    'motor': dict(
        MOUNT_INTERFACE=((0., 0., 0.), (0., 0., -1.)),        # flange face
        OUTPUT_SHAFT=((0., 0., -8.), (0., 0., -1.)),           # shaft tip
        SHAFT_ROOT=((0., 0., -2.), (0., 0., -1.)),             # spigot face
        ELECTRICAL_CONNECTOR=((0., -16., 25.), (0., -1., 0.)),  # receptacle tip
        SERVICE_EXTRACTION_AXIS=((0., 0., 0.), (0., 0., 1.)),
        FASTENER_POINTS=_MOTOR_BOLTS),
    'gearbox': dict(
        MOUNT_INTERFACE=((0., 0., 19.), (0., 0., 1.)),         # top flange face
        INPUT_SHAFT=((0., 0., 19.), (0., 0., 1.)),             # coupling face
        OUTPUT_SHAFT=((0., 0., -7.), (0., 0., -1.)),           # pinion tip
        OUTPUT_ROOT=((0., 0., -3.), (0., 0., -1.)),
        SERVICE_EXTRACTION_AXIS=((0., 0., 0.), (-1., 0., 0.)),
        FASTENER_POINTS=[(-15.5, y, z) for y in (-7, 7) for z in (3, 13)]),
    'encoder': dict(
        MOUNT_INTERFACE=((0., 0., 0.), (0., 0., -1.)),
        SHAFT_INTERFACE=((0., 0., -5.), (0., 0., -1.)),         # bore insertion tip
        ELECTRICAL_CONNECTOR=((0., 0., 16.), (0., 0., 1.)),
        SERVICE_EXTRACTION_AXIS=((0., 0., 0.), (0., 0., 1.)),
        FASTENER_POINTS=[(5.4*math.cos(t*math.tau/3), 5.4*math.sin(t*math.tau/3), 1.7) for t in range(3)]),
    'sensor': dict(
        MOUNT_INTERFACE=((0., 0., 0.), (0., 0., -1.)),
        ELECTRICAL_CONNECTOR=((0., -11., 5.), (0., -1., 0.)),
        ORIENTATION_REFERENCE=((0., 0., 10.8), (0., 1., 0.)),
        SERVICE_EXTRACTION_AXIS=((0., 0., 0.), (0., 0., 1.)),
        FASTENER_POINTS=[(x, y, 2.) for x in (-11, 11) for y in (-4, 4)]),
}

# Fixed mating interfaces owned by the structure, assembly design units (AZ frame for
# rotating roles, mount frame for IMU/current sensor). Values reproduce the accepted
# baseline layout exactly.
SEATS = {'az_motor': (-50., 17., 101.), 'gearbox': (-50., 17., 99.), 'el_motor': (-31., -141., 205.),
         'encoder': (53., 0., 81.), 'imu': (49., -44., 17.), 'current_sensor': (-61., -47., 22.)}
# The gearbox top flange (its MOUNT_INTERFACE face at z=99) pilots into the fixed 'AZ gearbox adapter
# ring' generated for the installed variant (antenna_geometry.gearbox_adapter), which is screwed to the
# underside of the AZ motor saddle (the motor flange sits on the saddle top, z=101); the base plate is
# additionally clamped by the two 'AZ gearbox hanger strap' plates when the variant reaches them.
SEAT_NAMES = {'az_motor': 'AZ motor saddle', 'gearbox': 'AZ gearbox adapter ring', 'el_motor': 'EL motor adapter flange',
              'encoder': 'Encoder instrument boss', 'imu': 'IMU instrument pad', 'current_sensor': 'Deck junction box top'}
# Couplings: fixed coaxial interfaces, (start, end) along the axis.
COUPLINGS = {
    # z 96..101: gearbox input bore (top flange z 95..99) + AZ motor saddle bore (z 99..101)
    'AZ_COUPLING': dict(axis_point=(-50., 17., 96.), direction=(0., 0., 1.), span=(0., 5.)),
    'AZ_DRIVEN_AXIS': dict(axis_point=(-50., 17., 77.), direction=(0., 0., 1.), span=(-6., 0.)),  # pinion zone, meshes with the stationary 'AZ ring gear (representative)' (OD 50, z 72..74.5)
    'EL_REDUCER_INPUT': dict(axis_point=(-26., -141., 205.), direction=(-1., 0., 0.), span=(-3., 0.)),
    'ENCODER_BORE': dict(axis_point=(53., 0., 81.), direction=(1., 0., 0.), span=(-6., 0.)),   # bore r2.2 of the stationary encoder boss
}
# The encoder is mounted on the stationary pedestal (boss on the ring gear) and does not
# rotate with the azimuth stage it senses (radial read head facing the rotating slew housing;
# REPRESENTATIVE, reading mechanism not modelled).
ROTATING = {'az_motor', 'el_motor', 'gearbox'}

# Cable route: fixed support/clamp anchors (assembly design units); the first point is
# always the installed instance's semantic ELECTRICAL_CONNECTOR.
ROUTES = {
    'az_motor': dict(name='AZ motor power lead', radius=1.0, plug=2.9, stage='AZ',
                     supports=[(-64., -10., 120.), (-64., -10., 98.), (-34., -10., 94.)]),
    'el_motor': dict(name='EL motor power lead', radius=1.0, plug=2.9, stage='AZ',
                     supports=[(-68., -145., 195.), (-25., -121., 172.), (-25., -121., 128.), (-25., -50., 99.)]),   # clamps on the fork upright face
    # Stationary leads (stage BASE) drop to the deck plate top (z=6; lead centre z=6.8 = lying on
    # it), run along the plate outside the base flange (r65) and the IMU pad, and terminate inside
    # the deck junction box (x -73.5..-48.5, y -57..-37, z 6..22).
    'encoder': dict(name='Encoder signal lead', radius=.8, plug=2.3, stage='BASE',
                    supports=[(79., -6., 62.), (76., -14., 34.), (73., -26., 12.), (71., -40., 7.), (68., -58., 7.), (58., -67., 7.), (20., -67., 7.), (-20., -67., 7.), (-44., -65., 7.5), (-55., -55., 9.)]),
    'imu': dict(name='IMU signal lead', radius=.8, plug=2.3, stage='BASE',
                supports=[(46., -70., 14.), (40., -71.5, 8.), (30., -71.5, 7.), (10., -71.5, 7.), (-20., -71.5, 7.), (-44., -70., 7.5), (-56., -60., 9.), (-60., -55., 10.)]),
    'current_sensor': dict(name='Current sensor signal lead', radius=.8, plug=2.3, stage='BASE',
                           supports=[(-61., -66., 20.), (-55., -61., 15.), (-53., -56., 15.)]),
}
PLUG_LENGTH = 5.0       # coupling nut + strain-relief boot, design units
LEAD = 6.0              # straight exit beyond the boot before the first bend
PARK = (7.0, -2.5)      # disconnected plug: pulled out along exit axis, lowered slightly
CABLE_SAMPLES = 40
TUBE_SIDES = 10
PLUG_SIDES = 16


def _unit(v):
    v = np.asarray(v, float); return v/max(np.linalg.norm(v), 1e-12)


def anchors(role):
    return FAMILY_ANCHORS[FAMILY[role]]


def local_scale(variant_scale):
    """Variant scale is (radial_u, radial_v, axial) in the component's own frame."""
    return np.asarray(variant_scale if variant_scale is not None else (1., 1., 1.), float)


def qt_scale(role, variant_scale):
    """Relative scale along mount-frame Qt axes (BenchComponent scale / BASE_SIZE)."""
    full = hardware_rotation(role)
    # For axis-aligned hardware the rotation is a signed permutation, so the scale of
    # local axis k lands on the Qt axis where column k is non-zero.
    scale = np.ones(3)
    for k in range(3):
        scale[int(np.argmax(np.abs(full[:, k])))] = local_scale(variant_scale)[k]
    return scale


def _mesh_qt(role, local):
    """Hardware local design units -> unscaled mount-frame Qt metres (mesh coords*BASE).

    engineering_bench.hardware_rotation already includes the assembly->Qt map."""
    return hardware_rotation(role) @ np.asarray(local, float) * SCALE


def to_design(qt):
    """Mount-frame Qt metres -> assembly design units."""
    return QT.T @ np.asarray(qt, float) / SCALE


def to_qt(design):
    return QT @ np.asarray(design, float) * SCALE


# Relocatable components: the IMU installation (assembly instance.installation.position_m, vessel-body metres,
# the SAME value the physics lever arm uses) is the single source of truth for its 3D seat. SEATS['imu'] is the
# seat at the baseline installation; a relocation moves the seat by the installation delta, so the lever arm and
# the 3D box agree. Vessel body axes (x, y, z-down) map to assembly design axes as (x, -y, -z) (scene.P vs QT).
BASELINE_INSTALLATION_M = {'imu': (0., 0., 0.)}
SEAT_FRAMES = {'imu': ('vessel_body', 'mount')}     # parent frames whose position_m this module can place


def installation_delta_design(role, installation):
    """Design-unit seat delta of a relocated component, or None when its installation frame cannot be placed here."""
    base = BASELINE_INSTALLATION_M.get(role)
    if base is None or installation is None or installation.parent_frame not in SEAT_FRAMES[role]:
        return None
    return np.array([1., -1., -1.])*(np.asarray(installation.position_m, float) - np.asarray(base))/SCALE


def derived_seat(role, installation=None):
    """Seat of ``role`` in design units: the fixed seat plus the installation delta when the graph carries a placeable relocation."""
    delta = installation_delta_design(role, installation)
    return np.asarray(SEATS[role], float) + (0. if delta is None else delta)


def seat_origin(role, s=None, seat=None):
    """Node origin (mount-frame Qt, azimuth 0) placing MOUNT_INTERFACE on its seat (``seat`` design units, default the fixed SEATS entry).

    ``s`` is the rendered relative scale along Qt axes (node size / BASE_SIZE)."""
    s = np.ones(3) if s is None else np.asarray(s, float)
    point, _ = anchors(role)['MOUNT_INTERFACE']
    return to_qt(SEATS[role] if seat is None else seat) - s*_mesh_qt(role, point)


def fastener_offsets(role, s=None):
    """Service bolt offsets relative to the node origin, Qt mount frame, rendered scale."""
    s = np.ones(3) if s is None else np.asarray(s, float)
    return [(s*_mesh_qt(role, p)).tolist() for p in anchors(role)['FASTENER_POINTS']]


# ---------------------------------------------------------------- cable routing
def _catmull(points, samples):
    """Centripetal Catmull-Rom through all control points; endpoints retained exactly."""
    P = [np.asarray(p, float) for p in points]
    P = [P[0] + (P[0]-P[1])] + P + [P[-1] + (P[-1]-P[-2])]
    segments = []
    for i in range(1, len(P)-2):
        p0, p1, p2, p3 = P[i-1], P[i], P[i+1], P[i+2]
        def tj(ti, a, b): return ti + max(np.linalg.norm(b-a), 1e-6)**.5
        t0 = 0.; t1 = tj(t0, p0, p1); t2 = tj(t1, p1, p2); t3 = tj(t2, p2, p3)
        segments.append((p0, p1, p2, p3, t0, t1, t2, t3, np.linalg.norm(p2-p1)))
    total = sum(s[-1] for s in segments)
    result = []
    for (p0, p1, p2, p3, t0, t1, t2, t3, length) in segments:
        n = max(2, int(round(samples*length/max(total, 1e-9))))
        for k in range(n):
            t = t1 + (t2-t1)*k/n
            a1 = (t1-t)/(t1-t0)*p0 + (t-t0)/(t1-t0)*p1
            a2 = (t2-t)/(t2-t1)*p1 + (t-t1)/(t2-t1)*p2
            a3 = (t3-t)/(t3-t2)*p2 + (t-t2)/(t3-t2)*p3
            b1 = (t2-t)/(t2-t0)*a1 + (t-t0)/(t2-t0)*a2
            b2 = (t3-t)/(t3-t1)*a2 + (t-t1)/(t3-t1)*a3
            result.append((t2-t)/(t2-t1)*b1 + (t-t1)/(t2-t1)*b2)
    result.append(np.asarray(points[-1], float))
    return _resample(np.array(result), samples)


def _resample(path, count):
    """Fixed vertex count => fixed GPU topology; uniform arc-length spacing."""
    seg = np.linalg.norm(np.diff(path, axis=0), axis=1)
    s = np.concatenate([[0.], np.cumsum(seg)])
    target = np.linspace(0., s[-1], count)
    return np.stack([np.interp(target, s, path[:, j]) for j in range(3)], axis=1)


def plug_pose(role, state, old_tip, old_dir, new_tip=None, new_dir=None, u=0.):
    """Plug seat point and axis (design units) for a connector state. Visual only."""
    old_tip, old_dir = np.asarray(old_tip, float), _unit(old_dir)
    park = old_tip + old_dir*PARK[0] + np.array([0., 0., PARK[1]])
    if state in ('CONNECTED', 'UNLOCKING'):
        return old_tip, old_dir, True
    if state == 'DISCONNECTING':
        e = _smooth(u); return old_tip*(1-e) + park*e, old_dir, False
    if state == 'PARKED' or new_tip is None:
        return park, old_dir, False
    new_tip, new_dir = np.asarray(new_tip, float), _unit(new_dir)
    if state == 'RECONNECTING':
        e = _smooth(u); return park*(1-e) + new_tip*e, _unit(old_dir*(1-e) + new_dir*e), e >= 1.
    return new_tip, new_dir, True


def _smooth(x):
    x = max(0., min(1., float(x))); return x*x*(3-2*x)


def cable_path(role, tip, direction):
    """Connector-driven route: plug boot -> straight exit lead -> fixed clamps/supports."""
    route = ROUTES[role]
    tip, direction = np.asarray(tip, float), _unit(direction)
    start = tip + direction*PLUG_LENGTH
    lead = start + direction*LEAD
    controls = [start, lead] + [np.asarray(p, float) for p in route['supports']]
    return _catmull(controls, CABLE_SAMPLES)


def tube_vertices(path, radius, sides=TUBE_SIDES):
    """Rotation-minimizing frame tube. Fixed topology for a fixed sample count."""
    path = np.asarray(path, float); n = len(path)
    tangents = np.gradient(path, axis=0); tangents /= np.maximum(np.linalg.norm(tangents, axis=1)[:, None], 1e-12)
    ref = np.array([0., 0., 1.]) if abs(tangents[0][2]) < .9 else np.array([0., 1., 0.])
    u = _unit(np.cross(ref, tangents[0])); frames = []
    for i in range(n):
        if i:
            u = u - tangents[i]*np.dot(u, tangents[i]); u = _unit(u)
        frames.append((u, np.cross(tangents[i], u)))
    angles = np.linspace(0, math.tau, sides, endpoint=False)
    vertices, normals = [], []
    for p, (a, b) in zip(path, frames):
        for t in angles:
            nrm = a*math.cos(t) + b*math.sin(t); vertices.append(p + nrm*radius); normals.append(nrm)
    # Cap centres
    vertices += [path[0], path[-1]]; normals += [-tangents[0], tangents[-1]]
    return np.array(vertices), np.array(normals)


def tube_indices(count, sides=TUBE_SIDES):
    tris = []
    for i in range(count-1):
        for k in range(sides):
            j = (k+1) % sides
            a, b, c, d = i*sides+k, i*sides+j, (i+1)*sides+j, (i+1)*sides+k
            tris += [(a, b, c), (a, c, d)]
    c0, c1 = count*sides, count*sides+1
    for k in range(sides):
        j = (k+1) % sides
        tris.append((c0, j, k)); tris.append((c1, (count-1)*sides+k, (count-1)*sides+j))
    return tris


def plug_profile(radius):
    """Coupling nut + tapered boot, (r, axial) from the receptacle tip outwards."""
    return [(radius*.0, -.8), (radius, -.8), (radius, 2.2), (radius*.78, 2.6), (radius*.62, 3.2),
            (radius*.42, PLUG_LENGTH), (0., PLUG_LENGTH)]


def plug_vertices(tip, direction, radius, sides=PLUG_SIDES):
    tip, w = np.asarray(tip, float), _unit(direction)
    u = _unit(np.cross(np.array([0., 0., 1.]) if abs(w[2]) < .9 else np.array([0., 1., 0.]), w)); v = np.cross(w, u)
    profile = plug_profile(radius); vertices, normals = [], []
    for (r0, z0), (r1, z1) in zip(profile, profile[1:]):
        for k in range(sides):
            for t in (k, k+1):
                ang = math.tau*t/sides; d = u*math.cos(ang) + v*math.sin(ang)
                n = _unit(d*(z1-z0) - w*(r1-r0)) if abs(z1-z0)+abs(r1-r0) > 0 else w
                vertices += [tip + d*r0 + w*z0, tip + d*r1 + w*z1]; normals += [n, n]
    return np.array(vertices), np.array(normals)


def plug_indices(sides=PLUG_SIDES, profile_points=7):
    tris = []
    for seg in range(profile_points-1):
        for k in range(sides):
            base = (seg*sides + k)*4
            tris += [(base, base+2, base+3), (base, base+3, base+1)]
    return tris


# ---------------------------------------------------------------- service state
def connector_state(role, sequence_frame=None, mode='NORMAL', serviced_role=None):
    """Per-role connector state from the presentation sequence, never from physics."""
    if sequence_frame is not None and role == serviced_role:
        return sequence_frame.get('connector', dict(state='CONNECTED', u=0.))
    if mode == 'EXPLODED':
        return dict(state='PARKED', u=1.)
    return dict(state='CONNECTED', u=0.)


def scale_of(node):
    """Recover the relative Qt scale from a presentation node."""
    return np.asarray(node['size'], float)/BASE_SIZE


def node_anchor(node, name):
    """Anchor of a presentation node in mount-frame Qt (azimuth 0), using its seat origin."""
    role = node['kind'] if node['kind'] in FAMILY else node.get('meshKind')
    origin = np.asarray(node['seat_local'] if node.get('seat_local') is not None else seat_origin(role, scale_of(node)), float)
    origin = origin + np.asarray(node.get('service_delta_local', (0., 0., 0.)), float)
    s = scale_of(node); spec = anchors(role)[name]
    if name == 'FASTENER_POINTS':
        return [origin + s*_mesh_qt(role, p) for p in spec]
    point, direction = spec
    return origin + s*_mesh_qt(role, point), _unit(hardware_rotation(role) @ np.asarray(direction, float))


def cable_states(nodes, sequence_frame=None, mode='NORMAL', serviced_role=None, candidate=None):
    """Cable plug/route for each connected role, design units in the stage frame."""
    by_kind = {n['kind']: n for n in nodes}
    result = {}
    for role, route in ROUTES.items():
        node = by_kind.get(role)
        if node is None or not node.get('instanceId'):
            continue
        state = connector_state(role, sequence_frame, mode, serviced_role)
        old = node.get('seated_old') or node
        tip_q, dir_q = node_anchor(dict(old, service_delta_local=(0., 0., 0.)), 'ELECTRICAL_CONNECTOR')
        new_tip = new_dir = None
        if role == serviced_role and candidate is not None:
            seated_new = dict(candidate, kind=role, service_delta_local=(0., 0., 0.))
            nt, nd = node_anchor(seated_new, 'ELECTRICAL_CONNECTOR'); new_tip, new_dir = to_design(nt), QT.T @ nd
        tip, direction, mated = plug_pose(role, state['state'], to_design(tip_q), QT.T @ dir_q,
                                          new_tip, new_dir, state.get('u', 0.))
        result[role] = dict(route=route['name'], stage=route['stage'], state=state['state'], mated=bool(mated),
                            plug_tip=tip.tolist(), plug_direction=direction.tolist(),
                            path=cable_path(role, tip, direction).tolist(), radius=route['radius'], plug_radius=route['plug'])
    return result


# ---------------------------------------------------------------- numerical QA
def _coaxial(point, direction, coupling):
    c = COUPLINGS[coupling]; a = np.asarray(c['axis_point'], float); w = _unit(c['direction'])
    d = np.asarray(point, float) - a
    radial = float(np.linalg.norm(d - w*np.dot(d, w)))
    align = float(abs(np.dot(_unit(direction), w)))
    return radial, align, float(np.dot(d, w))


def _overlap(a0, a1, b0, b1):
    lo, hi = max(min(a0, a1), min(b0, b1)), min(max(a0, a1), max(b0, b1))
    return max(0., hi-lo)


def attachment_report(nodes, cables=None, tolerance=1e-6):
    """World-space anchor-pair checks in design units (1 unit = SCALE metres)."""
    checks = []
    def add(name, value, ok, detail=''):
        checks.append(dict(pair=name, value=float(value), passed=bool(ok), detail=detail))
    by_kind = {n['kind']: n for n in nodes if n.get('instanceId')}
    for role, node in by_kind.items():
        if role not in FAMILY:
            continue
        mount, _ = node_anchor(node, 'MOUNT_INTERFACE')
        gap = float(np.linalg.norm(to_design(mount) - np.asarray(node.get('seat_design', SEATS[role]))))
        add(f'{role}.MOUNT_INTERFACE <-> {SEAT_NAMES[role]}', gap, gap <= tolerance, 'design units')
        bolts = node_anchor(node, 'FASTENER_POINTS')
        offsets = node.get('fastener_offsets')
        if offsets is not None:
            origin = np.asarray(node.get('seat_local'), float)
            err = max(float(np.linalg.norm(to_design(origin + np.asarray(o)) - to_design(b))) for o, b in zip(offsets, bolts))
            add(f'{role}.FASTENER_POINTS <-> service fasteners', err, err <= tolerance and len(offsets) == len(bolts))
    if 'az_motor' in by_kind:
        n = by_kind['az_motor']; tip, d = node_anchor(n, 'OUTPUT_SHAFT'); root, _ = node_anchor(n, 'SHAFT_ROOT')
        radial, align, _ = _coaxial(to_design(tip), QT.T @ d, 'AZ_COUPLING')
        c = COUPLINGS['AZ_COUPLING']; z = lambda p: float(np.dot(to_design(p) - np.asarray(c['axis_point']), c['direction']))
        engage = _overlap(z(tip), z(root), *c['span'])
        add('az_motor.OUTPUT_SHAFT <-> AZ coupling (radial)', radial, radial <= tolerance)
        add('az_motor.OUTPUT_SHAFT <-> AZ coupling (axis alignment)', align, abs(align-1) <= 1e-9)
        add('az_motor.OUTPUT_SHAFT <-> AZ coupling (engagement)', engage, engage >= 2., '>= 2 design units')
    if 'gearbox' in by_kind:
        n = by_kind['gearbox']; face, d = node_anchor(n, 'INPUT_SHAFT')
        radial, align, axial = _coaxial(to_design(face), QT.T @ d, 'AZ_COUPLING')
        add('gearbox.INPUT_SHAFT <-> AZ coupling (radial)', radial, radial <= tolerance)
        add('gearbox.INPUT_SHAFT <-> AZ coupling (face inside coupling)', axial, 0. <= axial <= 5.)
        tip, d = node_anchor(n, 'OUTPUT_SHAFT'); root, _ = node_anchor(n, 'OUTPUT_ROOT')
        radial, align, _ = _coaxial(to_design(tip), QT.T @ d, 'AZ_DRIVEN_AXIS')
        c = COUPLINGS['AZ_DRIVEN_AXIS']; z = lambda p: float(np.dot(to_design(p) - np.asarray(c['axis_point']), c['direction']))
        engage = _overlap(z(tip), z(root), *c['span'])
        add('gearbox.OUTPUT_SHAFT <-> AZ driven axis (radial)', radial, radial <= tolerance)
        add('gearbox.OUTPUT_SHAFT <-> AZ driven axis (engagement)', engage, engage >= 2., '>= 2 design units')
    if 'el_motor' in by_kind:
        n = by_kind['el_motor']; tip, d = node_anchor(n, 'OUTPUT_SHAFT'); root, _ = node_anchor(n, 'SHAFT_ROOT')
        radial, align, _ = _coaxial(to_design(tip), QT.T @ d, 'EL_REDUCER_INPUT')
        c = COUPLINGS['EL_REDUCER_INPUT']; z = lambda p: float(np.dot(to_design(p) - np.asarray(c['axis_point']), c['direction']))
        engage = _overlap(z(tip), z(root), *c['span'])
        add('el_motor.OUTPUT_SHAFT <-> EL reducer input (radial)', radial, radial <= tolerance)
        add('el_motor.OUTPUT_SHAFT <-> EL reducer input (engagement)', engage, engage >= 1.5, '>= 1.5 design units')
    if 'encoder' in by_kind:
        n = by_kind['encoder']; tip, d = node_anchor(n, 'SHAFT_INTERFACE')
        radial, align, axial = _coaxial(to_design(tip), QT.T @ d, 'ENCODER_BORE')
        add('encoder.SHAFT_INTERFACE <-> encoder bore (radial)', radial, radial <= tolerance)
        add('encoder.SHAFT_INTERFACE <-> encoder bore (depth inside boss)', -axial, 0. < -axial <= 6.)
    for role, cable in (cables or {}).items():
        node = by_kind.get(role)
        if node is None:
            continue
        tip, d = node_anchor(dict(node, service_delta_local=(0., 0., 0.)), 'ELECTRICAL_CONNECTOR')
        if cable['state'] in ('CONNECTED',):
            gap = float(np.linalg.norm(np.asarray(cable['plug_tip']) - to_design(tip)))
            add(f'{role}.ELECTRICAL_CONNECTOR <-> cable plug', gap, gap <= tolerance)
            dot = float(np.dot(_unit(cable['plug_direction']), QT.T @ d))
            add(f'{role}.ELECTRICAL_CONNECTOR <-> cable plug (axis)', dot, dot >= 1-1e-9)
        path = np.asarray(cable['path'], float)
        start = np.asarray(cable['plug_tip']) + _unit(cable['plug_direction'])*PLUG_LENGTH
        add(f'{role} cable continuity (plug boot -> lead)', float(np.linalg.norm(path[0]-start)), np.linalg.norm(path[0]-start) <= 1e-6)
        length = float(np.sum(np.linalg.norm(np.diff(path, axis=0), axis=1)))
        chord = float(np.linalg.norm(path[-1]-path[0]))
        ratio = length/max(chord, 1e-9)
        add(f'{role} cable slack ratio (length/chord)', ratio, 1.02 <= ratio <= 3.0, 'not taut, no runaway loop')
        turning = _turning(path)
        add(f'{role} cable total turning (deg)', turning, turning <= 540., 'no meaningless loop')
        inside = _inside_housing(node, path)
        add(f'{role} cable outside own housing (samples inside)', inside, inside == 0)
    return checks


def _turning(path):
    d = np.diff(path, axis=0); d = d/np.maximum(np.linalg.norm(d, axis=1)[:, None], 1e-12)
    dots = np.clip(np.sum(d[1:]*d[:-1], axis=1), -1, 1)
    return float(np.degrees(np.sum(np.arccos(dots))))


def _inside_housing(node, path):
    """Samples of the cable inside the installed component's main housing envelope."""
    role = node['kind']; s = scale_of(node); origin = np.asarray(node.get('seat_local'), float)
    R = hardware_rotation(role)
    envelope = {'motor': (10.5, 3., 30.), 'gearbox': (14., 0., 15.), 'encoder': (6.5, 2., 10.), 'sensor': (10., .5, 9.5)}[FAMILY[role]]
    radius, z0, z1 = envelope; count = 0
    for p in path:
        q = to_qt(p) - origin
        local = R.T @ (q/s) / SCALE
        if FAMILY[role] == 'sensor':
            if abs(local[0]) < 10 and abs(local[1]) < 7 and z0 < local[2] < z1: count += 1
        elif math.hypot(local[0], local[1]) < radius*.98 and z0 < local[2] < z1:
            count += 1
    return count


# ---------------------------------------------------------------- consistency check (graph + 3D)
PASS, FLOATING, PENETRATING, ORPHAN, DISCONNECTED, WRONG_PARENT, UNKNOWN, SHAPE_FAIL = (
    'PASS', 'FLOATING', 'PENETRATING', 'ORPHAN', 'DISCONNECTED', 'WRONG PARENT', 'UNKNOWN', 'SHAPE FAIL')
HARDWARE_LABEL = {'az_motor': 'AZ motor', 'el_motor': 'EL motor', 'gearbox': 'gearbox', 'encoder': 'encoder', 'imu': 'IMU',
                  'current_sensor': 'current sensor'}
_COUPLING_WORDS = ('coupling', 'driven axis', 'reducer input', 'encoder bore')


def _row(component, state, evidence, source):
    return dict(component=component, state=state, evidence=evidence, source=source)


def _graph_state(project, role):
    """(state, evidence, instance): ORPHAN / WRONG PARENT from the installed assembly parent links, else state None."""
    from marine_sat_sim.components.catalog import assembly_for, PARENT_TYPE
    ids = {c.type: c.id for c in project.graph.components}
    if role not in ids:
        return ORPHAN, f'{role} is not in the component graph', None
    assembly = assembly_for(project)
    instance = assembly.instances.get(ids[role])
    if instance is None:
        return ORPHAN, f'{role} has no installed instance', None
    parent = instance.parent_instance_id
    if not parent or parent not in assembly.instances:
        return ORPHAN, f'{role} instance has no parent in the assembly', instance
    expected = ids.get(PARENT_TYPE.get(role))
    if expected is not None and parent != expected:
        return WRONG_PARENT, f'parent is {parent}, structure expects {expected} ({PARENT_TYPE[role]})', instance
    return None, f'parent {parent}', instance


def _hardware_row(role, node, instance, fixed, report, mount_audit):
    ma = mount_audit
    name = HARDWARE_LABEL[role]
    delta = None
    if role in BASELINE_INSTALLATION_M:
        delta = installation_delta_design(role, instance.installation)
        if delta is None:
            return _row(name, UNKNOWN, f'{instance.installation.parent_frame} installation cannot be placed in the 3D bench', 'assembly installation')
    mine = [c for c in report if c['pair'].startswith(role + '.')]
    off = [c for c in mine if 'MOUNT_INTERFACE' in c['pair'] and not c['passed']]
    if off:
        return _row(name, FLOATING, f"mount interface {off[0]['value']:.3f} units off its seat", 'attachment_report')
    broken = [c for c in mine if not c['passed'] and any(w in c['pair'] for w in _COUPLING_WORDS)]
    if broken:
        return _row(name, DISCONNECTED, '; '.join(c['pair'] for c in broken), 'attachment_report')
    seat_part = ma.SEAT_PARTS.get(role, SEAT_NAMES[role]); seated, deep = False, []
    for h in ma.hardware_solids(role, seat=to_design(np.asarray(node['seat_local'], float)), scale=scale_of(node)):
        primitive = h['name'].split(': ', 1)[1]
        for q in fixed:
            if not ma._near(h, q, 1.):
                continue
            kind = ma.contact(h, q, ma.TOLERANCE_UNITS)
            if kind[0] in ('FACE', 'EMBEDDED', 'COARSE') and q['name'] == seat_part and primitive == ma.MOUNT_PRIMITIVE[FAMILY[role]]:
                seated = True
            elif kind[0] == 'PENETRATION':
                deep.append(f"{primitive} in {q['name']}")
    note = '' if delta is None or not np.any(delta) else f'; seat moved by the graph installation (delta {np.round(delta, 2).tolist()} design units)'
    if deep:
        return _row(name, PENETRATING, '; '.join(deep) + note, 'mount_audit.contact')
    if not seated:
        return _row(name, FLOATING, f'mount primitive touches no {seat_part} at its derived seat' + note, 'mount_audit.contact')
    return _row(name, PASS, f'seated on {seat_part}; couplings consistent' + note, 'attachment_report + mount_audit.contact')


def consistency_check(project, nodes=None, cables=None, structure=None):
    """Attachment consistency of one project: assembly parent links + 3D seat/contact/coupling/cable/fastener data.

    Returns rows dict(component, state, evidence, source); state is PASS, FLOATING, PENETRATING, ORPHAN, DISCONNECTED, WRONG PARENT,
    SHAPE FAIL or UNKNOWN. UNKNOWN = the data to decide does not exist (never a silent PASS). Presentation only: feeds no solver.
    ``structure`` = rendered fixed-structure inventory (default: engineering_bench.structure())."""
    from marine_sat_sim.components.catalog import assembly_for
    from marine_sat_sim.visualization import bench_components, mount_audit as ma
    from marine_sat_sim.visualization.engineering_bench import structure as build_structure
    assembly = assembly_for(project); types = {c.type: c.id for c in project.graph.components}
    if nodes is None:
        nodes = bench_components.assembly_nodes(assembly, types, [0., 0., 0.], 0.)
    cables = cable_states(nodes) if cables is None else cables
    inventory, geometry_error = structure, None
    if inventory is None:
        try:
            inventory = ma.rendered_inventory(build_structure())
        except Exception as error:                                        # geometry unavailable -> UNKNOWN rows, never PASS
            geometry_error = repr(error)
    report = attachment_report(nodes, cables)
    by_kind = {n['kind']: n for n in nodes if n.get('instanceId')}
    fixed = []
    if inventory is not None:
        fixed = [p for p in inventory if p.get('bbox_lo') is not None and not ma._is_fastener(p) and not ma._is_cable(p)
                 and p['group'] not in ma.ENCLOSURE_GROUPS]
        if 'gearbox' in by_kind:
            fixed.append(ma.gearbox_adapter_solid(scale_of(by_kind['gearbox'])))
    rows = []
    for role in ROLES:
        state, evidence, instance = _graph_state(project, role)
        if state:
            rows.append(_row(HARDWARE_LABEL[role], state, evidence, 'assembly parent link'))
        elif role not in by_kind:
            rows.append(_row(HARDWARE_LABEL[role], UNKNOWN, 'no 3D node', 'bench_components'))
        elif inventory is None:
            rows.append(_row(HARDWARE_LABEL[role], UNKNOWN, 'fixed-structure geometry unavailable: ' + str(geometry_error), 'engineering_bench.structure'))
        else:
            rows.append(_hardware_row(role, by_kind[role], instance, fixed, report, ma))
    for role, cable in cables.items():
        name = HARDWARE_LABEL[role]
        mine = [c for c in report if c['pair'].startswith(role + ' cable') or c['pair'].startswith(role + '.ELECTRICAL_CONNECTOR')]
        plug = [c for c in mine if 'ELECTRICAL_CONNECTOR' in c['pair']]
        connected = cable['state'] == 'CONNECTED' and bool(plug) and all(c['passed'] for c in plug)
        rows.append(_row(name + ' connector', PASS if connected else DISCONNECTED, f"plug state {cable['state']}", 'attachment_report'))
        bad = [c for c in mine if not c['passed'] and 'ELECTRICAL_CONNECTOR' not in c['pair']]
        state = (DISCONNECTED if any('continuity' in c['pair'] for c in bad) else PENETRATING if any('own housing' in c['pair'] for c in bad)
                 else SHAPE_FAIL if bad else PASS)
        rows.append(_row(name + ' cable', state, '; '.join(c['pair'] for c in bad) or 'continuous, slack, outside own housing', 'attachment_report'))
        rows.append(_row(name + ' cable supports', UNKNOWN, f"{len(ROUTES[role]['supports'])} route anchor points carry no clamp solid in the graph or inventory", 'ROUTES (anchors only)'))
    fastener = [c for c in report if 'FASTENER_POINTS' in c['pair']]
    rows.append(_row('hardware fasteners', (PASS if all(c['passed'] for c in fastener) else DISCONNECTED) if fastener else UNKNOWN,
                     f'{len(fastener)} role fastener sets checked' if fastener else 'no fastener data', 'attachment_report'))
    if inventory is None:
        for label in ('structure fasteners (washer seats)', 'cable clamps', 'RF electronics'):
            rows.append(_row(label, UNKNOWN, 'fixed-structure geometry unavailable: ' + str(geometry_error), 'engineering_bench.structure'))
    else:
        washers = ma.washer_seats(inventory)
        gap = [w['name'] for w in washers if w['status'] == 'GAP']; buried = [w['name'] for w in washers if w['status'] == 'EMBEDDED']
        rows.append(_row('structure fasteners (washer seats)', FLOATING if gap else PENETRATING if buried else PASS if washers else UNKNOWN,
                         f'{len(washers)} washers; GAP {len(gap)}, EMBEDDED {len(buried)}', 'mount_audit.washer_seats'))
        audit = ma.audit(inventory)
        for label, picked in (('cable clamps', [r for r in audit if 'clamp' in r['name'].lower()]),
                              ('RF electronics', [r for r in audit if r['group'] == 'RF_ELECTRONICS'])):
            floating = [r['name'] for r in picked if r['status'] == 'FLOATING']; deep = [r['name'] for r in picked if r['status'] == 'PENETRATION']
            rows.append(_row(label, UNKNOWN if not picked else FLOATING if floating else PENETRATING if deep else PASS,
                             f'{len(picked)} audited parts; floating {len(floating)}, penetrating {len(deep)}', 'mount_audit.audit'))
    rows.append(_row('wind instrument', UNKNOWN, 'mast/yard mount comes from vessel-mesh constants (wind_instrument.YARD_*), not from the component graph or the fixed-structure inventory',
                     'wind_instrument'))
    return rows
