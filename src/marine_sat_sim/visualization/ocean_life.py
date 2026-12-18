"""OCEAN LIFE — presentation-layer fish around the vessel. VISUAL ONLY.

Representative environment detail: a few dozen fish of three visual classes (small schooling fish,
medium pelagic fish, an occasional larger fish) swim under the visual sea surface in three zones
(near the vessel, mid distance, far environment). Simple presentation-level schooling (cohesion,
alignment, separation), a hull avoidance volume and a water-surface constraint keep them plausible.

NOT a hydrodynamic, biological or behavioural model: fish never influence vessel dynamics, waves,
antenna control, the solver or any scientific output. Their deeper average swimming in rough seas
is a readability choice (REPRESENTATIVE), not a biological response model.
"""
from __future__ import annotations
import numpy as np

DENSITY = {'OFF': 0, 'LOW': 18, 'NORMAL': 42, 'HIGH': 84}
MIN_SUBMERGENCE_M = .6            # minimum depth below the local visual surface
HULL_HALF_LENGTH = 15.5           # presentation-level avoidance volume (Research Vessel II footprint + margin)
HULL_HALF_BEAM = 4.0
AVOID_MARGIN = 3.5
FAR_LIMIT = 150.                  # beyond this radius fish are culled (never spawned)
# visual classes: (length m, cruise speed m/s, preferred depth band m, colour)
CLASSES = {'small': (.35, .9, (.9, 2.4), '#d9e4e8'), 'medium': (.95, 1.4, (1.6, 4.5), '#9db6c2'), 'large': (2.0, 1.1, (2.8, 7.), '#6b8794')}
ZONES = {'near': (9., 30.), 'mid': (30., 80.), 'far': (80., 140.)}   # spawn never inside the hull avoidance volume (abeam is allowed)


def population(density):
    """Deterministic composition per density: schools of small fish, scattered medium fish, rare large fish."""
    n = DENSITY.get(str(density).upper(), 0)
    if n == 0:
        return []
    small = int(round(n*.62)); large = max(1, int(round(n*.06))); medium = max(0, n - small - large)
    schools = max(1, small//8)
    fish = []
    for s in range(schools):
        count = small//schools + (1 if s < small % schools else 0)
        zone = ('near', 'mid', 'far')[s % 3]
        fish += [dict(cls='small', school=s, zone=zone) for _ in range(count)]
    fish += [dict(cls='medium', school=-1, zone=('near', 'mid', 'far')[i % 3]) for i in range(medium)]
    fish += [dict(cls='large', school=-1, zone=('mid', 'far')[i % 2]) for i in range(large)]
    return fish


class OceanLife:
    """Frame-rate independent fish motion (explicit integration with dt clamped to 0.1 s)."""

    def __init__(self, density='NORMAL', seed=7, hs_m=1.):
        self.rng = np.random.default_rng(seed); self.density = str(density).upper(); self.hs = float(hs_m)
        spec = population(self.density); self.n = len(spec)
        self.cls = np.array([f['cls'] for f in spec]); self.school = np.array([f['school'] for f in spec])
        self.length = np.array([CLASSES[c][0] for c in self.cls]); self.cruise = np.array([CLASSES[c][1] for c in self.cls])
        self.phase = self.rng.uniform(0, 2*np.pi, self.n)
        self.pos = np.zeros((self.n, 2)); self.vel = np.zeros((self.n, 2)); self.depth = np.zeros(self.n); self.target_depth = np.zeros(self.n)
        self.y = np.zeros(self.n); self.last_t = None
        self.zone_max = np.array([ZONES[f['zone']][1] for f in spec])
        centres = {}
        clear = HULL_HALF_LENGTH + AVOID_MARGIN + 3.
        def spawn(r0, r1):
            for _ in range(64):                      # never spawn inside the hull avoidance volume (vessel at origin)
                ang = self.rng.uniform(0, 2*np.pi); rad = self.rng.uniform(r0, r1)
                p = np.array([rad*np.cos(ang), rad*np.sin(ang)])
                if abs(p[0]) >= clear or abs(p[1]) >= HULL_HALF_BEAM + AVOID_MARGIN + 3.:
                    return p
            return np.array([clear + r1, 0.])
        for i, f in enumerate(spec):
            r0, r1 = ZONES[f['zone']]
            if f['school'] >= 0:
                if f['school'] not in centres:
                    centres[f['school']] = spawn(r0 + 3., r1)
                self.pos[i] = centres[f['school']] + self.rng.normal(0, 1.2, 2)
            else:
                self.pos[i] = spawn(r0, r1)
            heading = self.rng.uniform(0, 2*np.pi)
            self.vel[i] = self.cruise[i]*np.array([np.cos(heading), np.sin(heading)])
            lo, hi = CLASSES[f['cls']][2]; self.target_depth[i] = self.rng.uniform(lo, hi)
        self.depth = self.target_depth.copy()
        self.set_sea(hs_m)

    def set_sea(self, hs_m):
        """REPRESENTATIVE readability rule: rougher visual sea → deeper average swimming (not biology)."""
        self.hs = float(hs_m); extra = .6*max(self.hs - 1., 0.)
        for c, (_, _, (lo, hi), _) in CLASSES.items():
            mask = self.cls == c
            self.target_depth[mask] = np.clip(self.target_depth[mask], lo + extra, hi + extra)

    def step(self, t, vessel_xz=(0., 0.), vessel_yaw=0., surface=None):
        """Advance to time t (s). surface(x, z) -> local visual surface height (m, Qt Y-up); None = mean level."""
        if self.n == 0:
            return
        if self.last_t is None:
            self.last_t = t
        dt = float(np.clip(t - self.last_t, 0., .1)); self.last_t = t
        if dt <= 0.:
            self._place(surface); return
        acc = np.zeros_like(self.vel)
        # Schooling (cohesion / alignment / separation) inside each school.
        for s in np.unique(self.school[self.school >= 0]):
            idx = np.where(self.school == s)[0]
            p = self.pos[idx]; v = self.vel[idx]
            centre = p.mean(0); mean_v = v.mean(0)
            acc[idx] += .35*(centre - p) + .9*(mean_v - v)
            d = p[:, None, :] - p[None, :, :]; dist = np.linalg.norm(d, axis=2) + np.eye(len(idx))*1e3
            push = (d/np.maximum(dist, .05)[:, :, None])*np.clip(1.4 - dist, 0., None)[:, :, None]
            acc[idx] += 2.2*push.sum(1)
        # Gentle wandering for everyone (smooth, time-based).
        acc += .25*np.c_[np.cos(.37*t + self.phase), np.sin(.31*t + 1.7*self.phase)]
        # Vessel avoidance: turn away from the hull volume (in the vessel frame) and dive.
        c, s = np.cos(vessel_yaw), np.sin(vessel_yaw)
        rel = self.pos - np.asarray(vessel_xz, float)
        u = rel[:, 0]*c + rel[:, 1]*s; w = -rel[:, 0]*s + rel[:, 1]*c
        inside = (np.abs(u) < HULL_HALF_LENGTH + AVOID_MARGIN) & (np.abs(w) < HULL_HALF_BEAM + AVOID_MARGIN)
        if inside.any():
            ui, wi = u[inside], w[inside]
            across = np.sign(wi + 1e-9)*(HULL_HALF_BEAM + AVOID_MARGIN) - wi          # shortest across-ship exit
            along = np.sign(ui + 1e-9)*(HULL_HALF_LENGTH + AVOID_MARGIN) - ui         # shortest along-ship exit
            use_along = np.abs(along) < np.abs(across)
            exit_u = np.where(use_along, np.sign(along), 0.); exit_w = np.where(use_along, 0., np.sign(across))
            away_world = np.c_[exit_u*c - exit_w*s, exit_u*s + exit_w*c]              # vessel frame → world
            acc[inside] += 6.0*away_world*self.cruise[inside, None]
            # cancel any velocity component pointing deeper into the hull volume
            v_in = (self.vel[inside]*away_world).sum(1)
            self.vel[inside] -= np.where(v_in < 0., v_in, 0.)[:, None]*away_world
            self.target_depth[inside] = np.maximum(self.target_depth[inside], 3.5)
        # Keep inside the far limit (soft recall toward the vessel neighbourhood).
        r = np.linalg.norm(rel, axis=1); far = r > FAR_LIMIT*.9                    # relative to the vessel
        if far.any():
            acc[far] += -.6*rel[far]/r[far, None]*self.cruise[far, None]
        # Weak zone keeping: fish that drift well beyond their zone wander back toward the vessel neighbourhood.
        drift = r > self.zone_max + 12.
        if drift.any():
            acc[drift] += -.12*rel[drift]/r[drift, None]*self.cruise[drift, None]
        self.vel += acc*dt
        speed = np.linalg.norm(self.vel, axis=1)
        self.vel *= (np.clip(speed, .4*self.cruise, 1.6*self.cruise)/np.maximum(speed, 1e-6))[:, None]
        self.pos += self.vel*dt
        # Depth: relax toward the target depth, then the surface constraint.
        self.depth += (self.target_depth - self.depth)*min(1., .8*dt)
        self._place(surface)

    def _place(self, surface):
        """Vertical placement: local visual surface height minus the (clamped) depth."""
        surf = surface(self.pos[:, 0], self.pos[:, 1]) if surface is not None else np.zeros(self.n)
        self.depth = np.maximum(self.depth, MIN_SUBMERGENCE_M)
        self.y = np.asarray(surf, float) - self.depth

    def frame(self):
        """Per-fish presentation rows: [x, y, z, heading_deg, length_m, class_index, phase, speed_norm]."""
        if self.n == 0:
            return []
        heading = np.degrees(np.arctan2(-self.vel[:, 1], self.vel[:, 0]))   # Qt: +x forward, yaw about +y
        cls_index = np.array([('small', 'medium', 'large').index(c) for c in self.cls])
        speed = np.linalg.norm(self.vel, axis=1)/self.cruise
        rows = np.c_[self.pos[:, 0], self.y, self.pos[:, 1], heading, self.length, cls_index, self.phase, speed]
        return [[float(v) for v in row] for row in rows]

    def report(self, vessel_xz=(0., 0.), vessel_yaw=0., surface=None):
        """Numerical QA for acceptance: submergence margins, hull clearance, zone counts."""
        surf = surface(self.pos[:, 0], self.pos[:, 1]) if surface is not None else np.zeros(self.n)
        c, s = np.cos(vessel_yaw), np.sin(vessel_yaw); rel = self.pos - np.asarray(vessel_xz, float)
        u = rel[:, 0]*c + rel[:, 1]*s; w = -rel[:, 0]*s + rel[:, 1]*c
        in_hull = ((np.abs(u) < HULL_HALF_LENGTH) & (np.abs(w) < HULL_HALF_BEAM)).sum()
        r = np.linalg.norm(rel, axis=1)
        return dict(count=int(self.n), min_submergence_m=float(np.min(surf - self.y)) if self.n else None,
                    fish_inside_hull_volume=int(in_hull), max_radius_m=float(r.max()) if self.n else 0.,
                    zones={k: int(((r >= a) & (r < b)).sum()) for k, (a, b) in ZONES.items()},
                    classes={k: int((self.cls == k).sum()) for k in CLASSES}, schools=int(len(np.unique(self.school[self.school >= 0]))))


def fish_mesh(segments=14, rings=9):
    """Representative fish silhouette (unit length along +x, nose at +0.5): spindle body with a
    vertical caudal fin. Three visual classes reuse it at different scale / colour. Project-original."""
    xs = np.linspace(-.5, .5, rings)
    body = []
    for x in xs:
        u = (x + .5)                                   # 0 tail .. 1 nose
        r = .16*np.sin(np.pi*u**.75)**.9 + .012         # body radius profile
        for k in range(segments):
            a = 2*np.pi*k/segments
            body.append([x, r*np.sin(a), .62*r*np.cos(a)])
    body = np.array(body)
    nose = [.5, 0., 0.]; tail = [-.5, 0., 0.]
    verts = [nose, tail] + body.tolist()
    faces = []
    for i in range(rings - 1):
        for k in range(segments):
            a = 2 + i*segments + k; b = 2 + i*segments + (k + 1) % segments
            c = a + segments; d = b + segments
            faces += [[a, c, b], [b, c, d]]
    for k in range(segments):                         # caps
        faces.append([0, 2 + (rings - 1)*segments + (k + 1) % segments, 2 + (rings - 1)*segments + k])
        faces.append([1, 2 + k, 2 + (k + 1) % segments])
    # caudal fin: two thin triangles behind the tail (double-sided via both windings)
    base = len(verts)
    verts += [[-.5, 0., 0.], [-.72, .17, 0.], [-.72, -.17, 0.], [-.58, 0., 0.]]
    faces += [[base, base + 1, base + 3], [base, base + 3, base + 2], [base, base + 3, base + 1], [base, base + 2, base + 3]]
    # dorsal fin
    base = len(verts)
    verts += [[.05, .14, 0.], [-.2, .15, 0.], [-.1, .26, 0.]]
    faces += [[base, base + 1, base + 2], [base, base + 2, base + 1]]
    return np.array(verts, float), np.array(faces, np.uint32)
