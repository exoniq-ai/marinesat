"""MECHANICAL MOUNTING INTEGRITY AUDIT of the antenna assembly geometry. Presentation QA only.

Invariant (NO FLOATING COMPONENT rule): every solid enclosure / housing part must have a
face-to-face contact with a non-cable solid (its mount or structure):

    COMPONENT -> MOUNT -> SUPPORT STRUCTURE -> ANTENNA / VESSEL STRUCTURE

A part whose only neighbours are cables (Rubber tubes) or fasteners, or whose nearest
solid is farther than the tolerance, is FLOATING. A part that interpenetrates a
neighbour deeper than the tolerance on every axis is PENETRATION (not a mount either).

UNITS: everything here is in antenna DESIGN UNITS of antenna_geometry. One design unit is
rendered as engineering_bench.SCALE metres = 6 mm (NOT a centimetre). TOLERANCE_UNITS 0.6
is therefore 3.6 mm on screen. ``*_cm`` key names are kept for compatibility and mean
design units.

Solids are taken from the per-part records of antenna_geometry.Assembly:
  * boxes            -> axis-aligned bounding box (bevels ignored, exact faces);
  * revolved parts   -> exact solid of revolution (root-frame origin, unit axis, closed
                        (r, axial) profile); all axes in the assembly are axis-aligned, so
                        cylinder/annulus end faces, radial fits and end-face contacts of a
                        box against a cylinder are tested exactly;
  * tubes (struts, cables) -> bounding box, reported as COARSE when they meet a revolve.
Fasteners get an exact 'washer seat' test (washer underside on a solid along the bolt axis).
"""
from __future__ import annotations
import math
import numpy as np

TOLERANCE_UNITS = 0.6            # design units (= 3.6 mm at the rendered scale)
TOLERANCE_CM = TOLERANCE_UNITS   # legacy alias: the value never was centimetres (D-10)
MIN_OVERLAP_FRACTION = .25       # shared face area / smaller face area
EMBED_FRACTION = .4              # overlap volume / smaller part volume: seated vs penetrating
ENCLOSURE_GROUPS = {'RADOME'}    # shells that contain everything are never 'contacts'
ENCLOSURE_PARTS = {'Opaque fiberglass radome'}   # the shell itself (skirt rings are real seats for their bolts)

CABLE_MATERIALS = {'Rubber'}
_EPS = 1e-7


def _is_fastener(part):
    n = part['name']
    return n.endswith(' washer') or n.endswith(' hex')


def _is_cable(part):
    return part['method'] == 'tube' and part['material'] in CABLE_MATERIALS


def _is_exact_revolve(part):
    r = part.get('revolve')
    if not r:
        return False
    axis = np.asarray(r['axis'], float)
    return np.count_nonzero(np.abs(axis) > 1e-9) == 1


def _audited(part):
    """Enclosures / housings / brackets / revolved housings: not cables, fasteners,
    structural tubes or the radome shell."""
    if part['bbox_lo'] is None or _is_cable(part) or _is_fastener(part):
        return False
    if part['group'] in ENCLOSURE_GROUPS:
        return False
    return part['method'] in ('box', 'revolve')


def rendered_inventory(assembly):
    """Inventory restricted to what the GUI renders from this assembly: parts routed to the
    replaceable-component meshes (role != None) and parts whose batched mesh was removed
    (e.g. obsolete looms popped by engineering_bench.structure) are left out."""
    return [p for p in assembly.inventory
            if p.get('role') is None and (p['group'], p['material']) in assembly.meshes]


# ----------------------------------------------------------------- bbox helpers
def _axis_gaps(p, q):
    lo1, hi1 = np.asarray(p['bbox_lo']), np.asarray(p['bbox_hi'])
    lo2, hi2 = np.asarray(q['bbox_lo']), np.asarray(q['bbox_hi'])
    return np.maximum(lo1-hi2, lo2-hi1)          # >0 separated, <0 overlapping, per axis


def _overlap(p, q, axis):
    lo1, hi1 = np.asarray(p['bbox_lo']), np.asarray(p['bbox_hi'])
    lo2, hi2 = np.asarray(q['bbox_lo']), np.asarray(q['bbox_hi'])
    return max(0., min(hi1[axis], hi2[axis])-max(lo1[axis], lo2[axis]))


def _volume(part):
    size = np.asarray(part['bbox_hi'])-np.asarray(part['bbox_lo'])
    return float(np.prod(np.maximum(size, 1e-6)))


# ----------------------------------------------------------------- revolve helpers
def _rev(part):
    """(origin, k, sign, profile): axis index k and sign of an axis-aligned revolve."""
    r = part['revolve']; axis = np.asarray(r['axis'], float)
    k = int(np.argmax(np.abs(axis))); sign = 1. if axis[k] > 0 else -1.
    return np.asarray(r['origin'], float), k, sign, r['profile']


def _slice(profile, z):
    """Radial intervals [(r0, r1), ...] of the revolved region at axial coordinate z."""
    closed = list(profile) + ([profile[0]] if tuple(profile[0]) != tuple(profile[-1]) else [])
    def crossings(zz):
        rs = []
        for (r0, z0), (r1, z1) in zip(closed, closed[1:]):
            if abs(z1-z0) < 1e-12:
                continue
            if (z0 <= zz < z1) or (z1 <= zz < z0):
                rs.append(r0 + (r1-r0)*(zz-z0)/(z1-z0))
        rs.sort()
        return [(rs[i], rs[i+1]) for i in range(0, len(rs)-1, 2)]
    out = crossings(z-_EPS) + crossings(z+_EPS)
    if not out:
        return []
    out.sort(); merged = [list(out[0])]
    for a, b in out[1:]:
        if a <= merged[-1][1] + 1e-9:
            merged[-1][1] = max(merged[-1][1], b)
        else:
            merged.append([a, b])
    return [(max(0., a), b) for a, b in merged if b > 0]


def _zrange(profile):
    zs = [z for _, z in profile]
    return min(zs), max(zs)


def _local(part, point):
    """(radial, axial) of a root-frame point in the revolve's own axis coordinates."""
    origin, k, sign, _ = _rev(part)
    d = np.asarray(point, float) - origin
    z = sign*d[k]; d2 = np.delete(d, k)
    return float(np.hypot(d2[0], d2[1])), float(z)


def _tube_distance(part, point):
    """Distance from a point to the tube's centre polyline."""
    pts = np.asarray(part['tube']['points'], float); q = np.asarray(point, float); best = math.inf
    for a, b in zip(pts, pts[1:]):
        ab = b-a; L = float(ab@ab)
        t = 0. if L < 1e-12 else min(1., max(0., float((q-a)@ab)/L))
        best = min(best, float(np.linalg.norm(q-(a+ab*t))))
    return best


def _inside(part, point, tol=0.):
    """Point strictly inside a solid by more than tol (box: bbox; revolve/tube: exact)."""
    if part.get('tube'):
        return _tube_distance(part, point) < part['tube']['radius'] - tol
    if _is_exact_revolve(part):
        rad, z = _local(part, point)
        z0, z1 = _zrange(_rev(part)[3])
        if not (z0 + tol < z < z1 - tol):
            return False
        return any(a + tol < rad < b - tol for a, b in _slice(_rev(part)[3], z))
    lo, hi = np.asarray(part['bbox_lo']), np.asarray(part['bbox_hi'])
    return bool(np.all(np.asarray(point) > lo + tol) and np.all(np.asarray(point) < hi - tol))


def _interval_gap(a, b):
    """Signed gap between 1-D intervals: >0 separated, <0 overlapping."""
    return max(a[0]-b[1], b[0]-a[1])


def _rect_annulus_fraction(lo2, hi2, centre, intervals, n=24):
    """Area of (rectangle ∩ annulus) / min(rectangle, annulus) by grid sampling in the plane."""
    xs = np.linspace(lo2[0], hi2[0], n); ys = np.linspace(lo2[1], hi2[1], n)
    X, Y = np.meshgrid(xs, ys); R = np.hypot(X-centre[0], Y-centre[1])
    inside = np.zeros_like(R, bool)
    for a, b in intervals:
        inside |= (R >= a) & (R <= b)
    rect = float((hi2[0]-lo2[0])*(hi2[1]-lo2[1]))
    ann = sum(math.pi*(b*b-a*a) for a, b in intervals)
    area = inside.mean()*rect
    return float(area/max(min(rect, ann), 1e-9)), area


def _rev_volume(part, n=48):
    origin, k, sign, profile = _rev(part); z0, z1 = _zrange(profile); v = 0.
    for z in np.linspace(z0, z1, n+1)[:-1] + (z1-z0)/(2*n):
        v += sum(math.pi*(b*b-a*a) for a, b in _slice(profile, z))*(z1-z0)/n
    return v


def _box_rev_overlap_fraction(box, rev, n=8):
    lo, hi = np.asarray(box['bbox_lo']), np.asarray(box['bbox_hi'])
    pts = np.stack(np.meshgrid(*[np.linspace(lo[i], hi[i], n+2)[1:-1] for i in range(3)], indexing='ij'), -1).reshape(-1, 3)
    inside = sum(_inside(rev, p) for p in pts)
    vol = inside/len(pts)*_volume(box)
    return vol/max(min(_volume(box), _rev_volume(rev)), 1e-9)


def _contact_box_rev(box, rev, tolerance):
    """Box against an axis-aligned revolve: end-face contact (box face on the cylinder end),
    radial contact (box face resting on the cylinder side = saddle), overlap or gap."""
    origin, k, sign, profile = _rev(rev)
    z0, z1 = _zrange(profile)
    lo, hi = np.asarray(box['bbox_lo']), np.asarray(box['bbox_hi'])
    others = [i for i in range(3) if i != k]
    # axial interval of the box in the revolve's axial coordinate
    bz = sorted((sign*(lo[k]-origin[k]), sign*(hi[k]-origin[k])))
    g_ax = _interval_gap(bz, (z0, z1))
    lo2, hi2 = lo[others], hi[others]; c2 = origin[others]
    # radial span of the rectangle from the axis
    dx = np.maximum(0., np.maximum(lo2-c2, c2-hi2)); d_min = float(np.hypot(*dx))
    corners = [(x, y) for x in (lo2[0], hi2[0]) for y in (lo2[1], hi2[1])]
    d_max = max(math.hypot(x-c2[0], y-c2[1]) for x, y in corners)
    if abs(g_ax) <= tolerance:                                   # end-face candidate
        zf = z0 if bz[1] <= z0 + tolerance else z1
        intervals = _slice(profile, zf + (_EPS*4 if zf == z0 else -_EPS*4))
        fraction, area = _rect_annulus_fraction(lo2, hi2, c2, intervals)
        if area > 1e-9:
            return ('FACE', k, max(g_ax, 0.), fraction) if fraction >= MIN_OVERLAP_FRACTION else ('EDGE', k, max(g_ax, 0.), fraction)
    if g_ax > tolerance:
        return ('GAP', g_ax)
    # axial overlap (or touching): radial relation over the common axial span
    za, zb = max(bz[0], z0), min(bz[1], z1)
    stations = np.linspace(za, zb, 9) if zb > za else np.array([za])
    g_rad = math.inf
    for z in stations:
        for a, b in _slice(profile, z):
            g_rad = min(g_rad, _interval_gap((d_min, d_max), (a, b)))
    if g_rad == math.inf:
        return ('GAP', max(g_ax, 0.))
    if abs(g_rad) <= tolerance:                                  # saddle / radial seat
        fraction = (zb-za)/max(min(bz[1]-bz[0], z1-z0), 1e-9)
        return ('FACE', k, max(g_rad, 0.), fraction, 'RADIAL') if fraction >= MIN_OVERLAP_FRACTION else ('EDGE', k, max(g_rad, 0.), fraction)
    if g_rad > tolerance:
        return ('GAP', g_rad)
    depth = min(-g_rad, -g_ax if g_ax < 0 else math.inf)
    fraction = _box_rev_overlap_fraction(box, rev)
    if fraction <= 1e-9:
        if g_ax >= -tolerance:                                   # only touching axially: no overlap
            return ('GAP', 0.)
        # radial and axial intervals overlap deeper than the tolerance, so the solids do
        # intersect; the volume sampling grid only missed a thin corner overlap
        return ('EMBEDDED', depth, 0.)
    return ('EMBEDDED', depth, fraction) if fraction <= EMBED_FRACTION else ('PENETRATION', depth, fraction)


def _contact_rev_rev(p, q, tolerance):
    """Two axis-aligned revolves. Coaxial: exact annulus end faces / radial fits.
    Parallel but offset, or perpendicular: the smaller one is taken as its bbox (COARSE)."""
    op, kp, sp, prof_p = _rev(p); oq, kq, sq, prof_q = _rev(q)
    if kp == kq:
        d = oq - op; d[kp] = 0.
        if np.linalg.norm(d) <= tolerance:                        # coaxial
            shift = sp*(oq[kp]-op[kp])*1.; s = sp*sq
            def qz(z): return shift + s*z                         # q axial -> p axial
            zq = sorted((qz(_zrange(prof_q)[0]), qz(_zrange(prof_q)[1])))
            zp = _zrange(prof_p)
            g_ax = _interval_gap(zp, zq)
            def q_slice(z): return _slice(prof_q, (z-shift)/s)
            if abs(g_ax) <= tolerance:
                zf = zp[0] if zq[1] <= zp[0] + tolerance else zp[1]
                ip = _slice(prof_p, zf + (_EPS*4 if zf == zp[0] else -_EPS*4))
                iq = q_slice(zf + (-_EPS*4 if zf == zp[0] else _EPS*4))
                area = sum(max(0., min(b, d2)-max(a, c2))*math.pi*(min(b, d2)+max(a, c2)) for a, b in ip for c2, d2 in iq)
                ann = min(sum(math.pi*(b*b-a*a) for a, b in ip), sum(math.pi*(b*b-a*a) for a, b in iq))
                if area > 1e-9:
                    fraction = area/max(ann, 1e-9)
                    return ('FACE', kp, max(g_ax, 0.), fraction) if fraction >= MIN_OVERLAP_FRACTION else ('EDGE', kp, max(g_ax, 0.), fraction)
            if g_ax > tolerance:
                return ('GAP', g_ax)
            za, zb = max(zp[0], zq[0]), min(zp[1], zq[1])
            stations = np.linspace(za, zb, 9) if zb > za else np.array([za])
            g_rad = math.inf; overlap_area = 0.
            for z in stations:
                for a, b in _slice(prof_p, z):
                    for c2, d2 in q_slice(z):
                        g_rad = min(g_rad, _interval_gap((a, b), (c2, d2)))
                        lo_, hi_ = max(a, c2), min(b, d2)
                        if hi_ > lo_:
                            overlap_area += math.pi*(hi_*hi_-lo_*lo_)
            if g_rad == math.inf:
                return ('GAP', max(g_ax, 0.))
            if abs(g_rad) <= tolerance:
                fraction = (zb-za)/max(min(zp[1]-zp[0], zq[1]-zq[0]), 1e-9)
                return ('FACE', kp, max(g_rad, 0.), fraction, 'RADIAL') if fraction >= MIN_OVERLAP_FRACTION else ('EDGE', kp, max(g_rad, 0.), fraction)
            if g_rad > tolerance:
                return ('GAP', g_rad)
            vol = overlap_area/len(stations)*(zb-za)
            fraction = vol/max(min(_rev_volume(p), _rev_volume(q)), 1e-9)
            depth = min(-g_rad, -g_ax) if g_ax < 0 else -g_rad      # shallowest penetration direction
            return ('EMBEDDED', depth, fraction) if fraction <= EMBED_FRACTION else ('PENETRATION', depth, fraction)
    # non-coaxial: approximate the smaller part by its bounding box against the exact other
    small, big = (p, q) if _volume(p) <= _volume(q) else (q, p)
    kind = _contact_box_rev(small, big, tolerance)
    if kind[0] in ('EMBEDDED', 'PENETRATION'):
        return ('COARSE', kind[1])
    return kind


def contact(p, q, tolerance=TOLERANCE_UNITS):
    """Classify the pair (design units):
      ('FACE', axis, gap, fraction[, 'RADIAL'])  mating face contact (gap within tolerance,
                                      shared area); 'RADIAL' marks a cylindrical fit / saddle
      ('EMBEDDED', depth, fraction)   seated/welded into a neighbour (shallow overlap)
      ('COARSE', depth)               overlap judged on a bounding box only (tube or
                                      non-coaxial revolve neighbour)
      ('PENETRATION', depth, frac)    mostly inside another solid: not a mount
      ('EDGE', axis, gap, fraction)   touching on a sliver only
      ('GAP', distance)               separated."""
    p_rev, q_rev = _is_exact_revolve(p), _is_exact_revolve(q)
    p_box, q_box = p['method'] == 'box', q['method'] == 'box'
    if p_rev and q_rev:
        return _contact_rev_rev(p, q, tolerance)
    if p_box and q_rev:
        return _contact_box_rev(p, q, tolerance)
    if q_box and p_rev:
        return _contact_box_rev(q, p, tolerance)
    gaps = _axis_gaps(p, q)
    if np.all(gaps < -tolerance):
        depth = float(-gaps.max())
        if p['method'] == 'revolve' or q['method'] == 'revolve' or p['method'] == 'tube' or q['method'] == 'tube':
            return ('COARSE', depth)
        overlap = float(np.prod([_overlap(p, q, k) for k in range(3)]))
        fraction = overlap/min(_volume(p), _volume(q))
        return ('EMBEDDED', depth, fraction) if fraction <= EMBED_FRACTION else ('PENETRATION', depth, fraction)
    axis = int(np.argmax(gaps)); gap = float(gaps[axis])
    if abs(gap) <= tolerance:
        others = [k for k in range(3) if k != axis]
        area = _overlap(p, q, others[0])*_overlap(p, q, others[1])
        size = lambda part: (np.asarray(part['bbox_hi'])-np.asarray(part['bbox_lo']))
        face = min(size(p)[others[0]]*size(p)[others[1]], size(q)[others[0]]*size(q)[others[1]])
        fraction = float(area/face) if face > 0 else 0.
        if fraction >= MIN_OVERLAP_FRACTION:
            return ('FACE', axis, max(gap, 0.), fraction)
        return ('EDGE', axis, max(gap, 0.), fraction)
    return ('GAP', max(gap, 0.))


def _near(p, q, margin):
    return bool(np.all(_axis_gaps(p, q) <= margin))


def audit(inventory, tolerance=TOLERANCE_UNITS):
    """Per audited part: status SUPPORTED / FLOATING / PENETRATION with the supporting
    neighbour, the contact gap and the cable-only flag. Gap/depth values are design units
    (keys keep the historical ``_cm`` suffix)."""
    parts = [p for p in inventory if p.get('bbox_lo') is not None]
    report = []
    for p in parts:
        if not _audited(p):
            continue
        supports, penetrations, nearest, cable_touch = [], [], (float('inf'), None), False
        for q in parts:
            if q is p or _is_fastener(q) or q['group'] in ENCLOSURE_GROUPS:
                continue
            if not _near(p, q, 50.):
                continue
            kind = contact(p, q, tolerance)
            if _is_cable(q):
                if kind[0] in ('FACE', 'EDGE', 'EMBEDDED', 'COARSE', 'PENETRATION'):
                    cable_touch = True
                continue
            if kind[0] == 'FACE':
                supports.append(dict(name=q['name'], group=q['group'], kind='FACE' + (' (radial fit)' if len(kind) > 4 else ''),
                                     axis='xyz'[kind[1]], gap_cm=kind[2], face_fraction=kind[3]))
            elif kind[0] == 'EMBEDDED':
                supports.append(dict(name=q['name'], group=q['group'], kind='EMBEDDED', depth_cm=kind[1], gap_cm=0.))
            elif kind[0] == 'COARSE':
                supports.append(dict(name=q['name'], group=q['group'], kind='COARSE (bbox approximation)', depth_cm=kind[1], gap_cm=0.))
            elif kind[0] == 'PENETRATION':
                penetrations.append(dict(name=q['name'], group=q['group'], depth_cm=kind[1], volume_fraction=kind[2]))
            elif kind[0] in ('GAP', 'EDGE'):
                d = kind[1] if kind[0] == 'GAP' else kind[2]
                if d < nearest[0]:
                    nearest = (d, q['name'])
        if supports:
            status = 'SUPPORTED'
        elif penetrations:
            status = 'PENETRATION'
        else:
            status = 'FLOATING'
        report.append(dict(name=p['name'], group=p['group'], status=status, supports=supports,
                           penetrations=penetrations, nearest_solid=nearest[1],
                           nearest_gap_cm=None if nearest[1] is None else float(nearest[0]),
                           cable_only=bool(cable_touch and not supports)))
    return report


def summary(report):
    counts = {k: sum(1 for r in report if r['status'] == k) for k in ('SUPPORTED', 'FLOATING', 'PENETRATION')}
    counts['audited'] = len(report)
    counts['defects'] = [dict(name=r['name'], group=r['group'], status=r['status'], nearest=r['nearest_solid'],
                              gap_cm=r['nearest_gap_cm'], cable_only=r['cable_only']) for r in report if r['status'] != 'SUPPORTED']
    return counts


# ----------------------------------------------------------------- fasteners
def _ray(part, origin, direction, max_dist, step=.02):
    """Distance along ``direction`` from ``origin`` to the first point inside ``part``
    (boxes analytic; revolves sampled every ``step`` units). inf when nothing is hit."""
    o = np.asarray(origin, float); d = np.asarray(direction, float)
    if part['method'] == 'box' or not (_is_exact_revolve(part) or part.get('tube')):
        lo, hi = np.asarray(part['bbox_lo']), np.asarray(part['bbox_hi'])
        t0, t1 = -math.inf, math.inf
        for i in range(3):
            if abs(d[i]) < 1e-12:
                if not (lo[i]-1e-9 <= o[i] <= hi[i]+1e-9):
                    return math.inf
                continue
            a, b = (lo[i]-o[i])/d[i], (hi[i]-o[i])/d[i]
            t0, t1 = max(t0, min(a, b)), min(t1, max(a, b))
        if t1 < max(t0, 0.) - 1e-9 or t0 > max_dist:
            return math.inf
        return max(t0, 0.)
    for t in np.arange(0., max_dist + step, step):
        if _inside(part, o + d*t, -1e-6):
            return float(t)
    return math.inf


def washer_seats(inventory, tolerance=TOLERANCE_UNITS, reach=6.):
    """Exact fastener seat test. For every '* washer' part: the distance along the bolt axis
    from the washer underside (bolt origin) to the nearest non-fastener solid, and whether
    the washer centre is buried inside a solid.
      FACE      seated: 0 <= gap <= tolerance and the washer top is in air
      EMBEDDED  the washer (its mid-plane) lies inside a solid (hidden head)
      GAP       floating: nearest solid along the axis farther than tolerance (or none)"""
    parts = [p for p in inventory if p.get('bbox_lo') is not None and not _is_fastener(p) and not _is_cable(p)
             and p['name'] not in ENCLOSURE_PARTS]
    out = []
    for w in inventory:
        if not w['name'].endswith(' washer') or 'bolt' not in w:
            continue
        o = np.asarray(w['bolt']['origin'], float); ax = np.asarray(w['bolt']['axis'], float)
        mid = o + ax*.225
        probe = dict(bbox_lo=tuple(np.minimum(o - ax*reach, o + ax*2.) - .1), bbox_hi=tuple(np.maximum(o - ax*reach, o + ax*2.) + .1))
        buried = [p['name'] for p in parts if _near(probe, p, 0.) and _inside(p, mid, 1e-6)]
        best = (math.inf, None)
        for p in parts:
            if not _near(probe, p, 0.):
                continue
            t = _ray(p, o, -ax, reach)
            if t < best[0]:
                best = (t, p['name'])
        if buried:
            status, gap = 'EMBEDDED', 0.
        elif best[0] <= tolerance:
            status, gap = 'FACE', float(best[0])
        else:
            status, gap = 'GAP', (None if best[1] is None else float(best[0]))
        out.append(dict(name=w['name'][:-7], group=w['group'], status=status, gap_units=gap,
                        seat=best[1], buried_in=buried))
    return out


def load_path(inventory, name, chain, tolerance=TOLERANCE_UNITS):
    """Verify a declared load path COMPONENT -> MOUNT -> ... -> STRUCTURE: every consecutive
    pair of named parts (or a trailing group name) has a face contact. Returns the list of
    (from, to, gap) links (design units) and True when every link is in contact."""
    by_name = {}
    for p in inventory:
        if p.get('bbox_lo') is not None:
            by_name.setdefault(p['name'], []).append(p)
    links = []
    for a, b in zip(chain, chain[1:]):
        if b not in by_name:                                   # trailing group: the part belongs to it
            ok = any(p['group'] == b for p in by_name.get(a, []))
            links.append((a, b, 0. if ok else None)); continue
        best = None
        for p in by_name.get(a, []):
            for q in by_name[b]:
                kind = contact(p, q, tolerance)
                if kind[0] in ('FACE', 'EMBEDDED', 'COARSE'):
                    gap = kind[2] if kind[0] == 'FACE' else 0.
                    if best is None or gap < best:
                        best = gap
        links.append((a, b, best))
    return links, all(g is not None for _, _, g in links)


# ----------------------------------------------------------------- installed hardware
# Exact solids of the replaceable service hardware (engineering_bench.hardware) in the
# hardware's own frame (local +Z = installed interface axis, design units). Kept in step with
# hardware() by tests/test_master_mechanical.py (bounding boxes must agree).
#   ('ring', r, z0, z1, inner)            ring about local Z
#   ('revolve', profile, origin, axis)    general revolve
#   ('box', centre, size)
_SHAFT = 'shaft'                      # primitives allowed to enter a coupling / bore
HARDWARE_SOLIDS = {
    'motor': [('ring', 'mount flange', 12, 0, 3, 0), ('ring', 'spigot', 9, -2, 0, 0), ('ring', _SHAFT, 3, -8, -2, 0),
              ('revolve', 'housing', [(0, 3), (9.5, 3), (10.5, 5), (10.5, 27), (9, 30), (0, 30)], (0, 0, 0), (0, 0, 1)),
              ('ring', 'rear cap', 9.4, 28, 31, 0), ('ring', 'rear boss', 8.4, 31, 32, 0),
              ('box', 'connector housing', (0, -8, 25), (8, 8, 8)),
              ('revolve', 'receptacle', [(0, 0), (2.4, 0), (2.4, 4), (0, 4)], (0, -12, 25), (0, -1, 0))],
    'gearbox': [('ring', 'bottom flange', 13, -3, 0, 0), ('ring', 'housing', 14, 0, 15, 0), ('ring', 'top flange', 12.5, 15, 19, 0),
                ('ring', 'input stub', 5, 19, 23, 0), ('ring', _SHAFT + ' (pinion)', 3, -7, -3, 0),
                ('revolve', 'side flange', [(0, 0), (11, 0), (11, 2), (0, 2)], (-14, 0, 8), (-1, 0, 0)),
                ('box', 'mount plate', (0, 0, -2), (32, 30, 5))],
    'encoder': [('ring', 'mount flange', 7.4, 0, 2, 0), ('ring', 'housing', 6.5, 2, 10, 0), ('ring', 'cap', 6.6, 9, 11, 0),
                ('ring', _SHAFT, 2, -5, 0, 0), ('ring', 'connector base', 5.8, 10.6, 11.5, 0),
                ('ring', 'connector', 1.9, 11.5, 15, 0), ('ring', 'connector tip', 1.6, 14, 16, 0)],
    'sensor': [('box', 'housing', (0, 0, 5), (20, 14, 9)), ('box', 'lid seal', (0, 0, 9.3), (18.7, 12.7, .8)),
               ('box', 'lid', (0, 0, 10), (18, 12, .8)),
               ('box', 'mount foot', (-11, 0, 1), (5, 13, 2)), ('box', 'mount foot', (11, 0, 1), (5, 13, 2)),
               ('revolve', 'receptacle', [(0, 0), (2, 0), (2, 4), (0, 4)], (0, -7, 5), (0, -1, 0))],
}
MOUNT_PRIMITIVE = {'motor': 'mount flange', 'gearbox': 'top flange', 'encoder': 'mount flange', 'sensor': 'mount foot'}
# Fixed part that carries each attachments.SEAT_NAMES seat (seat label -> inventory part name).
SEAT_PARTS = {'el_motor': 'EL motor flange', 'current_sensor': 'Deck junction box', 'gearbox': 'AZ gearbox adapter ring'}


def hardware_solids(role, seat=None, scale=None):
    """Inventory-style records of the installed hardware of ``role`` in the assembly root frame.

    ``scale`` is the rendered relative scale along the mount-frame Qt axes (attachments.scale_of
    of the presentation node: variant scale x display-size proportion); None = default scale 1.
    The node origin is solved from the semantic seat exactly as bench_components does
    (attachments.seat_origin). Non-uniform radial scale of a revolve is taken as the larger
    radial factor (conservative envelope for clash checks)."""
    from .attachments import FAMILY, ROTATING, seat_origin, to_design
    from .engineering_bench import QT, hardware_rotation
    s = np.ones(3) if scale is None else np.asarray(scale, float)
    R = QT.T @ hardware_rotation(role)                       # hardware local -> design axes
    D = np.abs(QT).T @ s                                     # per design-axis scale factor
    origin = np.asarray(to_design(seat_origin(role, s)) if seat is None else seat, float)
    group = 'HARDWARE_' + ('AZ' if role in ROTATING else 'BASE')
    out = []
    for spec in HARDWARE_SOLIDS[FAMILY[role]]:
        kind, label = spec[0], spec[1]
        name = f'{role} hardware: {label}'
        if kind == 'box':
            c = origin + D*(R @ np.asarray(spec[2], float)); size = D*(np.abs(R) @ np.asarray(spec[3], float))
            out.append(dict(name=name, group=group, material='hardware', method='box', role=None,
                            bbox_lo=tuple(c - size/2), bbox_hi=tuple(c + size/2)))
            continue
        if kind == 'ring':
            r, z0, z1, inner = spec[2:]
            profile = [(inner, z0), (r, z0), (r, z1), (inner, z1), (inner, z0)]; o_l = (0., 0., 0.); ax_l = (0., 0., 1.)
        else:
            profile, o_l, ax_l = spec[2], spec[3], spec[4]
        o = origin + D*(R @ np.asarray(o_l, float)); ax = R @ np.asarray(ax_l, float)
        k = int(np.argmax(np.abs(ax))); others = [i for i in range(3) if i != k]
        a_s = float(D[k]); r_s = float(max(D[others[0]], D[others[1]]))
        profile = [(float(r)*r_s, float(z)*a_s) for r, z in profile]
        rmax = max(r for r, _ in profile); zs = [z for _, z in profile]
        lo = o.copy(); hi = o.copy()
        lo[k] = o[k] + min(ax[k]*min(zs), ax[k]*max(zs)); hi[k] = o[k] + max(ax[k]*min(zs), ax[k]*max(zs))
        for i in others:
            lo[i] -= rmax; hi[i] += rmax
        out.append(dict(name=name, group=group, material='hardware', method='revolve', role=None,
                        bbox_lo=tuple(lo), bbox_hi=tuple(hi),
                        revolve=dict(origin=tuple(o), axis=tuple(ax/np.linalg.norm(ax)), profile=profile)))
    return out


def gearbox_adapter_solid(scale=None):
    """Inventory record of the generated fixed 'AZ gearbox adapter ring' for an installed gearbox of
    rendered Qt scale ``scale`` (antenna_geometry.gearbox_adapter; the bore is taken at the larger
    radial factor, consistent with hardware_solids)."""
    from .antenna_geometry import gearbox_adapter
    d = gearbox_adapter(scale); cx, cy = d['center']; h = d['top']-d['bottom']
    profile = [(d['inner'], 0.), (d['outer'], 0.), (d['outer'], h), (d['inner'], h), (d['inner'], 0.)]
    return dict(name=d['name'], group='ROTATING_PLATFORM', material='Stainless', method='revolve', role=None,
                bbox_lo=(cx-d['outer'], cy-d['outer'], d['bottom']), bbox_hi=(cx+d['outer'], cy+d['outer'], d['top']),
                revolve=dict(origin=(cx, cy, d['bottom']), axis=(0., 0., 1.), profile=profile),
                ring=(d['inner'], d['outer'], 0., h))


def adapter_audit(structure_inventory, scale=None, tolerance=TOLERANCE_UNITS):
    """The generated gearbox adapter against the fixed rendered structure: list of
    (part, kind, value) for every non-GAP contact."""
    ad = gearbox_adapter_solid(scale); rows = []
    for q in structure_inventory:
        if q.get('bbox_lo') is None or _is_cable(q) or _is_fastener(q) or q['group'] in ENCLOSURE_GROUPS:
            continue
        if not _near(ad, q, 1.):
            continue
        kind = contact(ad, q, tolerance)
        if kind[0] != 'GAP':
            rows.append((q['name'], kind[0], float(kind[2] if kind[0] in ('FACE', 'EDGE') else kind[1])))
    return rows


def hardware_audit(structure_inventory, roles=None, tolerance=TOLERANCE_UNITS, scales=None):
    """Installed hardware against the FIXED rendered structure (design units): per hardware
    primitive the contacts with structure parts. ``scales`` maps role -> rendered Qt relative
    scale (attachments.scale_of(node)) for the installed variant; default scale 1. Returns a
    list of dict(role, primitive, part, kind, value) for every non-GAP contact."""
    from .attachments import ROLES, FAMILY, SEAT_NAMES
    fixed = [p for p in structure_inventory if p.get('bbox_lo') is not None and not _is_fastener(p)
             and not _is_cable(p) and p['group'] not in ENCLOSURE_GROUPS]
    roles = tuple(roles or ROLES)
    if 'gearbox' in roles:
        # the fixed adapter generated for the installed gearbox (rendered by the GUI with
        # antenna_geometry.gearbox_adapter_mesh) is part of the fixed structure it seats on
        fixed = fixed + [gearbox_adapter_solid((scales or {}).get('gearbox'))]
    rows = []
    for role in roles:
        for h in hardware_solids(role, scale=(scales or {}).get(role)):
            primitive = h['name'].split(': ', 1)[1]
            for q in fixed:
                if not _near(h, q, 1.):
                    continue
                kind = contact(h, q, tolerance)
                if kind[0] == 'GAP':
                    continue
                value = kind[2] if kind[0] in ('FACE', 'EDGE') else kind[1]
                rows.append(dict(role=role, primitive=primitive, part=q['name'], group=q['group'], kind=kind[0],
                                 value=float(value), radial=len(kind) > 4,
                                 is_seat=(q['name'] == SEAT_PARTS.get(role, SEAT_NAMES[role]) and primitive == MOUNT_PRIMITIVE[FAMILY[role]]),
                                 is_shaft=primitive.startswith(_SHAFT)))
    return rows
