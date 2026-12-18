"""Representative marine wind instrument: 3-cup anemometer + wind vane. PRESENTATION ONLY.

REPRESENTATIVE ENGINEERING GEOMETRY (generic proportions of a marine cup anemometer and
vane on yardarm clamps); NOT a manufacturer model, NOT OEM CAD. The instrument shows the
scenario's TRUE WIND (environment/wind/steady.SteadyWind: steady, horizontal, direction =
blowing TOWARD, clockwise from north). The model records no relative/apparent wind and the
vessel has zero forward speed, so no apparent wind is fabricated.

Rotor kinematics (representative, documented): cup-centre speed = U / CUP_FACTOR, so
omega = U / (CUP_FACTOR * ARM_RADIUS_M); first-order response with distance constant
DISTANCE_CONSTANT_M (tau = L / U) while accelerating, friction run-down tau when U -> 0.
Vane: shortest-path exponential settling. Both are integrated on the render timeline.
"""
from __future__ import annotations
import math

import numpy as np

CUP_FACTOR = 3.0              # cup-centre speed ratio ~1/3 of wind speed (typical 3-cup design)
ARM_RADIUS_M = 0.11           # hub axis to cup centre (representative marine cup anemometer)
DISTANCE_CONSTANT_M = 2.5     # representative anemometer distance constant
RUNDOWN_TAU_S = 3.0           # representative bearing friction run-down
VANE_TAU_S = 0.55             # representative vane settling
MAX_VISUAL_RATE_RAD_S = 38.0  # above this the rotor is drawn with a motion disc (no strobing)
DISPLAY_SCALE = 1.0           # drawn at true representative size (no exaggeration)
CLASSIFICATION = 'REPRESENTATIVE ENGINEERING GEOMETRY · NOT OEM CAD · shows TRUE WIND (scenario input)'

# Upper yardarm of the Research Vessel II mast, fitted to the runtime mesh (Qt vessel frame:
# +X forward, +Y up, +Z starboard). The yard is a tapered, swept plate: at the mast root it spans
# x 7.307..7.760, at the tip x 6.818..6.957; top y 10.495, underside y 10.421. Each sensor is
# bolted through the plate at the station |z| = 1.05 m (clear of the navigation lights at
# |z| 1.40-1.60 and inside the radar sweep's vertical clearance). Verified against the mesh by
# tests/test_recovery_wind_mount.py when the runtime cache is present.
YARD_TOP_Y = 10.495
YARD_BOTTOM_Y = 10.421
YARD = {'starboard': dict(root_z=0.020, tip_z=1.918), 'port': dict(root_z=-0.087, tip_z=-1.996)}
YARD_ROOT_X = (7.307, 7.760)
YARD_TIP_X = (6.818, 6.957)
MAST_FACE_Z = {'starboard': 0.043, 'port': -0.105}   # mast plate side faces (plate z -0.105..0.043)
MAST_X = (7.228, 7.604)                               # mast plate x extent at the top (x 7.228 at every height)
STATION_Z = 1.05
SIDES = {'anemometer': 'starboard', 'vane': 'port'}
TUBE_HEIGHT_M = 0.50
TUBE_RADIUS_M = 0.024
PLATE = (0.16, 0.012, 0.13)          # base plate (x, thickness, z)
UNDER_PLATE = (0.16, 0.010, 0.13)    # clamp plate under the yard
BOLTS = [(sx*0.06, sz*0.046) for sx in (-1, 1) for sz in (-1, 1)]
CABLE_RADIUS_M = 0.0045
HOUSING = {'anemometer': (0.030, 0.10), 'vane': (0.028, 0.09)}   # (radius, height) bearing housings
GLAND_Y = 10.30
GLAND_X = 7.275


def yard_span(side, z):
    """Yard plate x-range (aft, forward) at athwartship coordinate z."""
    y = YARD[side]; s = (abs(z) - abs(y['root_z']))/(abs(y['tip_z']) - abs(y['root_z']))
    s = min(max(s, 0.), 1.)
    return (YARD_ROOT_X[0] + s*(YARD_TIP_X[0] - YARD_ROOT_X[0]), YARD_ROOT_X[1] + s*(YARD_TIP_X[1] - YARD_ROOT_X[1]))


def mount_point(kind):
    """MAST_MOUNT: yard-top contact point under the sensor axis (vessel frame)."""
    side = SIDES[kind]; z = STATION_Z if side == 'starboard' else -STATION_Z
    a, f = yard_span(side, z)
    return (round((a + f)/2, 4), YARD_TOP_Y, z)


ANEMOMETER_MOUNT_M = mount_point('anemometer')
VANE_MOUNT_M = mount_point('vane')


# ---------------------------------------------------------------- kinematics
def rotor_rate(wind_m_s):
    """Representative steady rotor angular rate (rad/s) for a wind speed (m/s)."""
    return max(float(wind_m_s), 0.)/(CUP_FACTOR*ARM_RADIUS_M*DISPLAY_SCALE)


def rotor_rpm(wind_m_s):
    return rotor_rate(wind_m_s)*60./(2*math.pi)


def step_rotor(rate, wind_m_s, dt):
    """Advance the rotor rate one render step: accelerate with tau = L/U, run down otherwise."""
    target = rotor_rate(wind_m_s)
    tau = DISTANCE_CONSTANT_M/max(float(wind_m_s), .5) if target >= rate else RUNDOWN_TAU_S
    return target + (rate - target)*math.exp(-max(dt, 0.)/tau)


def wind_from_deg(toward_rad):
    """TRUE wind FROM direction (deg, clockwise from north) for a model 'toward' direction."""
    return (math.degrees(float(toward_rad)) + 180.) % 360.


def toward_rad(from_deg):
    return math.radians((float(from_deg) + 180.) % 360.)


def shortest_delta_deg(a, b):
    return (b - a + 540.) % 360. - 180.


def step_vane(angle_deg, target_deg, dt):
    """Shortest-path exponential settling of the vane (deg)."""
    return angle_deg + shortest_delta_deg(angle_deg, target_deg)*(1. - math.exp(-max(dt, 0.)/VANE_TAU_S))


def relative_from_deg(from_deg, heading_deg):
    """Wind-from angle relative to the bow, clockwise (deg, 0..360)."""
    return (float(from_deg) - float(heading_deg)) % 360.


# ---------------------------------------------------------------- geometry helpers
def _cylinder(radius, length, segments=20, axis='y', caps=True, origin=(0., 0., 0.)):
    t = np.linspace(0., 2*np.pi, segments, endpoint=False); c, s = np.cos(t), np.sin(t)
    ring0 = np.c_[radius*c, np.zeros(segments), radius*s]; ring1 = ring0 + [0., length, 0.]
    normals = np.c_[c, np.zeros(segments), s]
    v = [ring0, ring1]; n = [normals, normals]; idx = []
    for i in range(segments):
        j = (i + 1) % segments
        idx += [(i, segments + i, j), (j, segments + i, segments + j)]
    base = 2*segments
    if caps:
        for y, sign in ((0., -1.), (length, 1.)):
            ring = np.c_[radius*c, np.full(segments, y), radius*s]
            v += [ring, np.array([[0., y, 0.]])]; n += [np.tile([0., sign, 0.], (segments, 1)), np.array([[0., sign, 0.]])]
            centre = base + segments
            for i in range(segments):
                j = (i + 1) % segments
                idx.append((base + i, centre, base + j) if sign > 0 else (base + j, centre, base + i))
            base += segments + 1
    v = np.vstack(v); n = np.vstack(n); idx = np.asarray(idx)
    v, n = _orient(v, n, axis)
    return v + np.asarray(origin, float), n, idx


def _orient(v, n, axis):
    if axis == 'y':
        return v, n
    rot = {'x': np.array([[0., 1, 0], [-1, 0, 0], [0, 0, 1]]), 'z': np.array([[1., 0, 0], [0, 0, 1], [0, -1, 0]])}[axis]
    return v@rot.T, n@rot.T


def _box(size, origin=(0., 0., 0.)):
    sx, sy, sz = (np.asarray(size, float)/2)
    faces = [((1, 0, 0), (0, 1, 0), (0, 0, 1)), ((-1, 0, 0), (0, 1, 0), (0, 0, -1)), ((0, 1, 0), (0, 0, 1), (1, 0, 0)),
             ((0, -1, 0), (0, 0, -1), (1, 0, 0)), ((0, 0, 1), (1, 0, 0), (0, 1, 0)), ((0, 0, -1), (-1, 0, 0), (0, 1, 0))]
    v = []; n = []; idx = []
    h = np.array([sx, sy, sz])
    for f, (normal, a, b) in enumerate(faces):
        normal, a, b = (np.asarray(x, float) for x in (normal, a, b))
        centre = normal*h
        ea = a*h; eb = b*h
        quad = [centre - ea - eb, centre + ea - eb, centre + ea + eb, centre - ea + eb]
        v += quad; n += [normal]*4; o = 4*f; idx += [(o, o + 1, o + 2), (o, o + 2, o + 3)]
    return np.asarray(v) + np.asarray(origin, float), np.asarray(n), np.asarray(idx)


def _cup(radius, depth, segments=18, rings=6):
    """Open conical-hemispherical cup, opening toward +Z (double sided via reversed copy)."""
    v = []; n = []
    for r in range(rings + 1):
        phi = (r/rings)*(math.pi/2)
        rr = radius*math.sin(phi); zz = -depth*math.cos(phi)
        for s in range(segments):
            t = 2*math.pi*s/segments
            p = np.array([rr*math.cos(t), rr*math.sin(t), zz])
            v.append(p); nn = np.array([p[0]/radius**2, p[1]/radius**2, p[2]/depth**2]); n.append(nn/np.linalg.norm(nn))
    idx = []
    for r in range(rings):
        for s in range(segments):
            a = r*segments + s; b = r*segments + (s + 1) % segments; c = a + segments; d = b + segments
            idx += [(a, c, b), (b, c, d)]
    v = np.asarray(v); n = np.asarray(n); idx = np.asarray(idx)
    inner_idx = idx[:, ::-1] + len(v)
    return np.vstack([v, v]), np.vstack([-n, n]), np.vstack([idx, inner_idx])


def _merge(parts):
    vs, ns, ids = [], [], []; offset = 0
    for v, n, i in parts:
        vs.append(v); ns.append(n); ids.append(i + offset); offset += len(v)
    return np.vstack(vs).astype(np.float32), np.vstack(ns).astype(np.float32), np.vstack(ids).astype(np.uint32)


def _transform(part, rotation=None, translation=(0., 0., 0.)):
    v, n, i = part
    if rotation is not None:
        v = v@rotation.T; n = n@rotation.T
    return v + np.asarray(translation, float), n, i


def _rot_y(angle):
    c, s = math.cos(angle), math.sin(angle)
    return np.array([[c, 0., s], [0., 1., 0.], [-s, 0., c]])


def _hex(radius, height, origin):
    return _cylinder(radius, height, 6, 'y', True, origin)


def _tube_top():
    return PLATE[1] + TUBE_HEIGHT_M


def sensor_axis_height(kind):
    """Rotor hub / vane pivot height above MAST_MOUNT (top of the bearing housing)."""
    r, h = HOUSING[kind]
    return _tube_top() + 0.010 + h


def anchors(kind):
    """Semantic anchors in the mount frame (origin = MAST_MOUNT on the yard top, vessel axes).
    Each anchor is (point, unit direction); FASTENER_POINTS is a point list."""
    side = SIDES[kind]; out_z = 1. if side == 'starboard' else -1.
    top = _tube_top(); r, h = HOUSING[kind]
    connector = (-(r + 0.034), top + 0.010 + 0.022, 0.)
    return dict(
        MAST_MOUNT=((0., 0., 0.), (0., -1., 0.)),
        BASE_INTERFACE=((0., PLATE[1], 0.), (0., 1., 0.)),
        SENSOR_AXIS=((0., PLATE[1], 0.), (0., 1., 0.)),
        ANEMOMETER_AXIS=((0., sensor_axis_height(kind), 0.), (0., 1., 0.)) if kind == 'anemometer' else None,
        WIND_VANE_AXIS=((0., sensor_axis_height(kind), 0.), (0., 1., 0.)) if kind == 'vane' else None,
        ELECTRICAL_CONNECTOR=(connector, (-1., 0., 0.)),
        FASTENER_POINTS=[(bx, PLATE[1], bz) for bx, bz in BOLTS],
        OUTBOARD=(0., 0., out_z))


def cable_route(kind):
    """CABLE_ROUTE control points (vessel frame): connector -> down the tube (clamps) -> along the
    yard top near its aft edge (clamps) -> over the aft edge at the root -> down the mast side
    face -> cable gland. Representative routed cable; no flex/electrical model."""
    side = SIDES[kind]; m = np.asarray(mount_point(kind)); sign = 1. if side == 'starboard' else -1.
    a = anchors(kind); tip = np.asarray(a['ELECTRICAL_CONNECTOR'][0]) + m
    rc = CABLE_RADIUS_M; tube_x = m[0] - TUBE_RADIUS_M - rc - 0.001
    plug = tip + np.array([-0.022, 0., 0.])                                   # plug boot length
    pts = [plug, plug + np.array([-0.012, -0.020, 0.]), np.array([tube_x - 0.004, plug[1] - 0.06, m[2]]),
           np.array([tube_x, m[1] + 0.30, m[2]]), np.array([tube_x, m[1] + 0.12, m[2]]),
           np.array([tube_x, m[1] + PLATE[1] + rc + 0.012, m[2]])]
    plate_edge = m[0] - PLATE[0]/2
    pts.append(np.array([plate_edge + 0.012, m[1] + PLATE[1] + rc, m[2]]))
    pts.append(np.array([plate_edge - 0.014, m[1] + rc + 0.0005, m[2] - sign*0.010]))
    root = abs(YARD[side]['root_z'])
    for zz in np.linspace(abs(m[2]) - 0.11, root + 0.10, 4):                 # along the yard, 30 mm inside the aft edge
        aft, _ = yard_span(side, sign*zz)
        pts.append(np.array([aft + 0.030, YARD_TOP_Y + rc + 0.0005, sign*zz]))
    aft_root, _ = yard_span(side, sign*(root + 0.03))
    face = MAST_FACE_Z[side] + sign*(rc + 0.0008)
    pts += [np.array([aft_root - 0.002, YARD_TOP_Y + rc + 0.004, sign*(root + 0.045)]),
            np.array([aft_root - rc - 0.006, YARD_TOP_Y - 0.010, face + sign*0.012]),
            np.array([GLAND_X, YARD_BOTTOM_Y - 0.035, face]),
            np.array([GLAND_X, GLAND_Y + 0.030, face])]
    gland = np.array([GLAND_X, GLAND_Y, MAST_FACE_Z[side] + sign*0.030])
    return np.array(pts), gland


def cable_path(kind, samples=96):
    from .attachments import _resample
    pts, gland = cable_route(kind)
    dense = []
    for a, b in zip(pts[:-1], pts[1:]):                                       # straight runs, short rounded bends
        for t in np.linspace(0., 1., 6, endpoint=False):
            dense.append(a + (b - a)*t)
    dense.append(pts[-1]); dense.append(gland - np.array([0., 0., (1 if SIDES[kind] == 'starboard' else -1)*0.012]))
    return _resample(np.array(dense), samples)


def cable_clamps(kind):
    """Clamp centres on the routed cable (tube clamps + yard saddles), vessel frame."""
    pts, _ = cable_route(kind)
    return [pts[3], pts[4]] + list(pts[8:12:1])[1:3]


def _static(kind):
    """Mount + sensor body in the mount frame (origin MAST_MOUNT). The yard plate is clamped
    between the base plate and an under-plate by four through-bolts."""
    t = YARD_TOP_Y - YARD_BOTTOM_Y
    parts = [_box(PLATE, (0., PLATE[1]/2, 0.)), _box(UNDER_PLATE, (0., -t - UNDER_PLATE[1]/2, 0.))]
    for bx, bz in BOLTS:
        y0 = -t - UNDER_PLATE[1] - 0.012
        parts.append(_cylinder(0.006, PLATE[1] + t + UNDER_PLATE[1] + 0.012 + 0.009, 10, 'y', True, (bx, y0, bz)))  # bolt shank
        parts.append(_hex(0.0105, 0.007, (bx, PLATE[1], bz)))                           # bolt head
        parts.append(_cylinder(0.013, 0.002, 12, 'y', True, (bx, PLATE[1] - 0.0005, bz)))   # washer
        parts.append(_hex(0.0105, 0.009, (bx, -t - UNDER_PLATE[1] - 0.009, bz)))        # nut below
    parts.append(_cylinder(0.034, 0.045, 24, 'y', True, (0., PLATE[1], 0.)))             # welded socket
    for gx, gz, sx, sz in ((0.05, 0., 0.05, 0.005), (-0.05, 0., 0.05, 0.005), (0., 0.045, 0.005, 0.04), (0., -0.045, 0.005, 0.04)):
        parts.append(_box((sx, 0.05, sz), (gx*0.85, PLATE[1] + 0.025, gz*0.85)))          # gussets
    parts.append(_cylinder(TUBE_RADIUS_M, TUBE_HEIGHT_M, 20, 'y', True, (0., PLATE[1], 0.)))   # sensor tube
    top = _tube_top(); r, h = HOUSING[kind]
    parts.append(_cylinder(0.040, 0.010, 24, 'y', True, (0., top, 0.)))                 # adapter flange
    for k in range(4):
        ang = k*math.pi/2 + math.pi/4
        parts.append(_hex(0.0045, 0.005, (0.032*math.cos(ang), top + 0.010, 0.032*math.sin(ang))))
    parts.append(_cylinder(r, h, 24, 'y', True, (0., top + 0.010, 0.)))                 # bearing / sensor housing
    con, _ = anchors(kind)['ELECTRICAL_CONNECTOR']
    parts.append(_cylinder(0.0085, 0.034, 12, 'x', True, (-(r + 0.034), con[1], 0.)))    # receptacle (axis -X)
    parts.append(_cylinder(0.0105, 0.012, 6, 'x', True, (-(r + 0.012), con[1], 0.)))     # coupling nut
    return _merge(parts)


def _plug_and_cable(kind):
    """Plug boot, routed cable, clamps and cable gland, vessel frame (static)."""
    from .attachments import tube_vertices, tube_indices
    a = anchors(kind); m = np.asarray(mount_point(kind)); tip = np.asarray(a['ELECTRICAL_CONNECTOR'][0]) + m
    parts = [_cylinder(0.0098, 0.022, 12, 'x', True, tuple(tip + np.array([-0.022, 0., 0.])))]  # plug boot
    path = cable_path(kind)
    v, n = tube_vertices(path, CABLE_RADIUS_M, 10); idx = np.asarray(tube_indices(len(path), 10))
    parts.append((v, n, idx))
    pts, gland = cable_route(kind); sign = 1. if SIDES[kind] == 'starboard' else -1.
    for c in cable_clamps(kind)[:2]:                                                   # tube strap clamps
        parts.append(_cylinder(TUBE_RADIUS_M + 0.004, 0.012, 20, 'y', True, (m[0], c[1] - 0.006, m[2])))
        parts.append(_box((0.016, 0.012, 0.014), (c[0] - 0.003, c[1], c[2])))
    for c in cable_clamps(kind)[2:]:                                                   # yard saddle clamps
        parts.append(_box((0.026, 0.010, 0.018), (c[0], YARD_TOP_Y + 0.005, c[2])))
        parts.append(_box((0.026, 0.0035, 0.032), (c[0], YARD_TOP_Y + 2*CABLE_RADIUS_M + 0.0018, c[2])))
    parts.append(_cylinder(0.014, 0.030, 12, 'z', True, (gland[0], gland[1], MAST_FACE_Z[SIDES[kind]] + (0 if sign > 0 else -0.030))))
    return _merge(parts)


def anemometer_rotor():
    """Hub, three arms and three cups; rotates about +Y through the origin (hub axis)."""
    parts = [_cylinder(0.020, 0.030, 18, 'y', True, (0., 0., 0.)), _cylinder(0.007, 0.022, 8, 'y', True, (0., 0.030, 0.))]
    cup = _cup(0.032, 0.026)
    for k in range(3):
        ang = 2*math.pi*k/3
        rot = _rot_y(ang)
        parts.append(_transform(_cylinder(0.0040, ARM_RADIUS_M, 8, 'x', True, (0., 0.015, 0.)), rot))
        # Cup centre at the arm tip; the opening faces against the positive rotation sense.
        parts.append(_transform(_transform(cup, None, (0., 0.015, 0.)), rot, rot@np.array([ARM_RADIUS_M, 0., 0.])))
    return _merge(parts)


def rotor_disc():
    """Thin translucent annulus drawn only above MAX_VISUAL_RATE (motion disc, no strobing)."""
    segments = 48; t = np.linspace(0., 2*np.pi, segments, endpoint=False)
    r0, r1 = ARM_RADIUS_M - 0.034, ARM_RADIUS_M + 0.034
    v = np.r_[np.c_[r0*np.cos(t), np.full(segments, 0.015), r0*np.sin(t)], np.c_[r1*np.cos(t), np.full(segments, 0.015), r1*np.sin(t)]]
    nn = np.tile([0., 1., 0.], (2*segments, 1)); idx = []
    for i in range(segments):
        j = (i + 1) % segments; idx += [(i, segments + i, j), (j, segments + i, segments + j), (j, segments + i, i), (segments + j, segments + i, j)]
    return v.astype(np.float32), nn.astype(np.float32), np.asarray(idx, np.uint32)


def vane_rotor():
    """Vane on its pivot: nose + counterweight toward +X (points INTO the wind), fin toward -X."""
    parts = [_cylinder(0.016, 0.055, 16, 'y', True, (0., 0., 0.))]
    parts.append(_cylinder(0.0065, 0.52, 10, 'x', True, (-0.36, 0.032, 0.)))          # boom x -0.36 .. +0.16
    parts.append(_cylinder(0.018, 0.06, 14, 'x', True, (0.13, 0.032, 0.)))            # counterweight
    tip = np.array([[0.235, 0.032, 0.]])
    t = np.linspace(0., 2*np.pi, 14, endpoint=False)
    ring = np.c_[np.full(14, 0.19), 0.032 + 0.018*np.cos(t), 0.018*np.sin(t)]
    v = np.vstack([ring, tip]); nrm = np.vstack([np.c_[np.full(14, .45), np.cos(t), np.sin(t)], [[1., 0., 0.]]])
    nrm /= np.linalg.norm(nrm, axis=1)[:, None]
    parts.append((v, nrm, np.asarray([(i, (i + 1) % 14, 14) for i in range(14)])))
    parts.append(_box((0.20, 0.13, 0.004), (-0.27, 0.085, 0.)))                       # tail fin plate
    parts.append(_box((0.06, 0.024, 0.014), (-0.21, 0.042, 0.)))                       # fin clamp
    return _merge(parts)


def anemometer_static():
    return _static('anemometer')


def vane_static():
    return _static('vane')


def rotor_hub_height():
    return sensor_axis_height('anemometer')


def vane_pivot_height():
    return sensor_axis_height('vane')


def mount_report():
    """Numerical attachment QA (vessel frame, metres)."""
    t = YARD_TOP_Y - YARD_BOTTOM_Y; out = {}
    for kind, side in SIDES.items():
        m = np.asarray(mount_point(kind)); a = anchors(kind)
        aft, fwd = yard_span(side, m[2])
        corners_x = (m[0] - PLATE[0]/2, m[0] + PLATE[0]/2); corners_z = (m[2] - PLATE[2]/2, m[2] + PLATE[2]/2)
        span = [yard_span(side, z) for z in corners_z]
        margin = min(min(cx - sp[0], sp[1] - cx) for sp in span for cx in corners_x) if True else 0.
        bolts = [m + np.array([bx, 0., bz]) for bx, bz in BOLTS]
        bolt_margin = min(min(b[0] - yard_span(side, b[2])[0], yard_span(side, b[2])[1] - b[0]) for b in bolts)
        path = cable_path(kind); pts, gland = cable_route(kind)
        tip = np.asarray(a['ELECTRICAL_CONNECTOR'][0]) + m
        on_yard = [p for p in path if abs(p[2]) < abs(m[2]) - PLATE[2]/2 and abs(p[2]) > abs(YARD[side]['root_z']) + 0.05
                   and yard_span(side, p[2])[0] <= p[0] <= yard_span(side, p[2])[1]]
        lights = min(abs(abs(p[2]) - 1.40) for p in [m + np.array([0, 0, PLATE[2]/2*np.sign(m[2])])])
        out[kind] = dict(
            mount_world=m.tolist(),
            base_plate_gap_m=float((m[1]) - YARD_TOP_Y),                       # base plate underside on the yard top
            under_plate_gap_m=float(YARD_BOTTOM_Y - (m[1] - t)),               # clamp plate top on the yard underside
            plate_inside_yard_margin_m=float(margin), bolt_inside_yard_margin_m=float(bolt_margin),
            bolt_length_m=float(PLATE[1] + t + UNDER_PLATE[1] + 0.021), clamp_stack_m=float(PLATE[1] + t + UNDER_PLATE[1]),
            connector_to_plug_m=float(np.linalg.norm((tip + np.array([-0.022, 0., 0.])) - pts[0])),
            cable_start_to_plug_m=float(np.linalg.norm(path[0] - pts[0])),
            cable_end_to_gland_m=float(np.linalg.norm(path[-1] - (gland - np.array([0., 0., np.sign(m[2])*0.012])))),
            gland_on_mast_face_m=float(abs((gland[2] - np.sign(m[2])*0.030) - MAST_FACE_Z[side])),
            gland_inside_mast_x=bool(MAST_X[0] <= gland[0] <= MAST_X[1]),
            cable_min_height_above_yard_on_yard_m=float(min(p[1] for p in on_yard) - YARD_TOP_Y - CABLE_RADIUS_M) if on_yard else None,
            cable_samples_on_yard=len(on_yard),
            clearance_to_nav_light_m=float(lights),
            sensor_top_y=float(m[1] + sensor_axis_height(kind) + 0.05), radar_bottom_y=11.81)
    return out


def instrument_parts():
    """All meshes with their mount points; used by the viewport and by tests."""
    return dict(anemometer_static=anemometer_static(), anemometer_rotor=anemometer_rotor(), anemometer_disc=rotor_disc(),
                vane_static=vane_static(), vane_rotor=vane_rotor(), anemometer_cable=_plug_and_cable('anemometer'),
                vane_cable=_plug_and_cable('vane'), anemometer_mount=ANEMOMETER_MOUNT_M,
                vane_mount=VANE_MOUNT_M, rotor_hub_height=rotor_hub_height(), vane_pivot_height=vane_pivot_height(),
                arm_radius=ARM_RADIUS_M, classification=CLASSIFICATION,
                anchors={k: {n: v for n, v in anchors(k).items() if v is not None} for k in SIDES})
