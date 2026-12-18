"""Project-original satellite meshes. VISUAL_ONLY. Not Türksat and not Iridium geometry.

Local +X is the Earth-facing side. Dimensions are illustrative centimetres.
No mass, inertia, power, gain, or propellant is implied.
"""
import math
from collections import defaultdict

TAU = 2 * math.pi


def _sub(a, b):
    return tuple(x - y for x, y in zip(a, b))


def _add(a, b):
    return tuple(x + y for x, y in zip(a, b))


def _mul(a, k):
    return tuple(x * k for x in a)


def _cross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def _unit(a):
    n = math.sqrt(sum(x * x for x in a))
    return tuple(x / max(n, 1e-12) for x in a)


class Mesh:
    def __init__(self):
        self.vertices, self.normals, self.triangles, self.uvs = [], [], [], []

    def face(self, points, normals=None, uvs=None):
        offset = len(self.vertices)
        normal = _unit(_cross(_sub(points[1], points[0]), _sub(points[2], points[0])))
        self.vertices.extend(points)
        self.normals.extend(normals or [normal] * len(points))
        self.uvs.extend(uvs or [(0.0, 0.0)] * len(points))
        for i in range(1, len(points) - 1):
            self.triangles.append((offset, offset + i, offset + i + 1))

    def box(self, center, size):
        x, y, z = (s / 2 for s in size)
        c = center
        corners = [
            _add(c, (sx * x, sy * y, sz * z))
            for sx in (-1, 1) for sy in (-1, 1) for sz in (-1, 1)
        ]
        # 8 corners: 0 -x-y-z, 1 -x-y+z, 2 -x+y-z, 3 -x+y+z, 4 +x-y-z, 5 +x-y+z, 6 +x+y-z, 7 +x+y+z
        quads = (
            (4, 6, 7, 5), (0, 1, 3, 2), (2, 3, 7, 6), (0, 4, 5, 1), (1, 5, 7, 3), (0, 2, 6, 4),
        )
        for quad in quads:
            self.face([corners[i] for i in quad])

    def panel(self, origin, axis_u, axis_v, nu=6, nv=2):
        for j in range(nv):
            for i in range(nu):
                p00 = _add(origin, _add(_mul(axis_u, i / nu), _mul(axis_v, j / nv)))
                p10 = _add(origin, _add(_mul(axis_u, (i + 1) / nu), _mul(axis_v, j / nv)))
                p11 = _add(origin, _add(_mul(axis_u, (i + 1) / nu), _mul(axis_v, (j + 1) / nv)))
                p01 = _add(origin, _add(_mul(axis_u, i / nu), _mul(axis_v, (j + 1) / nv)))
                self.face([p00, p10, p11, p01])
                self.face([p00, p01, p11, p10])


def _part(meshes, material, mesh):
    target = meshes[material]
    offset = len(target.vertices)
    target.vertices.extend(mesh.vertices)
    target.normals.extend(mesh.normals)
    target.uvs.extend(mesh.uvs or [(0.0, 0.0)] * len(mesh.vertices))
    target.triangles.extend(tuple(i + offset for i in tri) for tri in mesh.triangles)


def build_geo():
    """Generic GEO communications satellite. Not a scaled cube with two plates."""
    meshes = defaultdict(Mesh)
    bus = Mesh()
    bus.box((0, 0, 0), (70, 80, 90))
    _part(meshes, 'MLI', bus)
    for sign in (-1, 1):
        radiator = Mesh()
        radiator.box((0, sign * 46, 0), (50, 3, 70))
        _part(meshes, 'Radiator', radiator)
        _solar_wing(meshes, (0, sign * 56, -34), (0, sign * 158, 0), (0, 0, 68), nu=8, nv=4)
        boom = Mesh()
        boom.box((0, sign * 50, 0), (4, 16, 4))
        _part(meshes, 'Structure', boom)
    reflector = Mesh()
    _reflector(reflector, (48, 0, 16), 30, 9, segments=16)
    _reflector(reflector, (42, 0, -24), 16, 5, segments=12)
    _part(meshes, 'Antenna', reflector)
    feed = Mesh()
    feed.box((62, 0, 16), (8, 4, 4))
    feed.box((52, 0, -24), (6, 3, 3))
    _part(meshes, 'Structure', feed)
    for sign in (-1, 1):
        rail = Mesh()
        rail.box((0, sign * 36, 42), (64, 3, 3))
        _part(meshes, 'Structure', rail)
    for y, z in ((-16, -20), (16, -20), (0, 24)):
        nozzle = Mesh()
        nozzle.box((-40, y, z), (8, 6, 6))
        _part(meshes, 'Structure', nozzle)
    return meshes


def build_leo():
    """Separate LEO identity. Not a uniform scale of the GEO mesh."""
    meshes = defaultdict(Mesh)
    bus = Mesh()
    bus.box((0, 0, 0), (36, 36, 48))
    _part(meshes, 'MLI', bus)
    for sign in (-1, 1):
        _solar_wing(meshes, (6, sign * 22, 4), (0, sign * 72, 8), (0, 0, 30), nu=6, nv=3)
    dish = Mesh()
    dish.box((22, 0, -6), (4, 16, 16))
    _part(meshes, 'Antenna', dish)
    for z in (-16, 16):
        bar = Mesh()
        bar.box((0, 0, z), (8, 28, 3))
        _part(meshes, 'Structure', bar)
    radiator = Mesh()
    radiator.box((-20, 0, 0), (2, 24, 30))
    _part(meshes, 'Radiator', radiator)
    return meshes


def build_marker():
    meshes = defaultdict(Mesh)
    mesh = Mesh()
    mesh.box((0, 0, 0), (12, 12, 12))
    _part(meshes, 'Marker', mesh)
    return meshes


def ribbon(points, width):
    """Thin presentation ribbon through already scaled points. Not an orbit solver."""
    mesh = Mesh()
    if len(points) < 2:
        return mesh
    for a, b in zip(points, points[1:]):
        direction = _unit(_sub(b, a))
        side = _unit(_cross(direction, (0, 0, 1)))
        if abs(side[0]) + abs(side[1]) + abs(side[2]) < 1e-6:
            side = (0, 1, 0)
        offset = _mul(side, width * 0.5)
        lift = _unit(_cross(direction, side))
        thick = _mul(lift, width * 0.5)
        mesh.face([_add(a, offset), _sub(a, offset), _sub(b, offset), _add(b, offset)])
        mesh.face([_add(a, thick), _sub(a, thick), _sub(b, thick), _add(b, thick)])
    return mesh


def star_field(count=48, radius_cm=160000.0):
    """Restrained presentation points. Not a catalog and not a measurement."""
    mesh = Mesh()
    for index in range(count):
        seed = (index * 47 + 13) % 997
        theta = (seed / 997.0) * math.pi
        phi = ((index * 89 + 5) % 997) / 997.0 * TAU
        direction = (
            math.sin(theta) * math.cos(phi),
            math.sin(theta) * math.sin(phi),
            math.cos(theta),
        )
        center = _mul(direction, radius_cm)
        mesh.box(center, (140, 140, 140))
    return mesh


def circle_points(radius_cm, segments=96, z=0.0):
    return [
        (radius_cm * math.cos(TAU * i / segments), radius_cm * math.sin(TAU * i / segments), z)
        for i in range(segments + 1)
    ]


def _solar_wing(meshes, origin, axis_u, axis_v, nu=8, nv=4):
    """One wing: a metallic backing and an inset cell grid. Not thousands of meshes."""
    backing = Mesh()
    backing.panel(origin, axis_u, axis_v, nu=1, nv=1)
    _part(meshes, 'Structure', backing)
    cells = Mesh()
    normal = _unit(_cross(axis_u, axis_v))
    inset = 0.16
    for face_sign in (1.0, -1.0):
        lifted = _add(origin, _mul(normal, 2.6 * face_sign))
        for j in range(nv):
            for i in range(nu):
                def corner(iu, iv, base=lifted, au=axis_u, av=axis_v):
                    return _add(base, _add(_mul(au, iu), _mul(av, iv)))
                u0, u1 = (i + inset) / nu, (i + 1 - inset) / nu
                v0, v1 = (j + inset) / nv, (j + 1 - inset) / nv
                quad = [corner(u0, v0), corner(u1, v0), corner(u1, v1), corner(u0, v1)]
                if face_sign < 0:
                    quad.reverse()
                cells.face(quad)
    _part(meshes, 'Solar', cells)


def _reflector(mesh, center, radius, depth, segments=16):
    """Generic earth-facing dish. Not an OEM reflector."""
    cx, cy, cz = center
    ring = []
    for index in range(segments):
        angle = TAU * index / segments
        ring.append((cx, cy + radius * math.cos(angle), cz + radius * math.sin(angle)))
    hub = (cx + depth, cy, cz)
    for index in range(segments):
        mesh.face([hub, ring[index], ring[(index + 1) % segments]])


def geographic_uv(theta, phi):
    """Equirectangular UV. No extra yaw. phi 0 is +X / longitude 0."""
    wrapped = (phi + math.pi) % TAU
    return (wrapped / TAU, theta / math.pi)


def earth_sphere(radius, segments=48):
    """Sphere whose UVs match Blue Marble: left edge longitude -180, top is north."""
    mesh = Mesh()
    columns = segments * 2
    for i in range(segments):
        theta0 = math.pi * i / segments
        theta1 = math.pi * (i + 1) / segments
        for k in range(columns):
            # Start at longitude 180 so no quad crosses the texture seam.
            phi0 = math.pi + TAU * k / columns
            phi1 = math.pi + TAU * (k + 1) / columns

            def point(theta, phi):
                return (
                    radius * math.sin(theta) * math.cos(phi),
                    radius * math.sin(theta) * math.sin(phi),
                    radius * math.cos(theta),
                )

            def uv(theta, phi):
                return ((phi - math.pi) / TAU, theta / math.pi)

            pts = [point(theta0, phi0), point(theta0, phi1), point(theta1, phi1), point(theta1, phi0)]
            uvs = [uv(theta0, phi0), uv(theta0, phi1), uv(theta1, phi1), uv(theta1, phi0)]
            mesh.face(pts, [_unit(p) for p in pts], uvs)
    return mesh


def uv_sphere(radius, segments=48):
    mesh = Mesh()
    for i in range(segments):
        theta0 = math.pi * i / segments
        theta1 = math.pi * (i + 1) / segments
        for k in range(segments * 2):
            phi0 = TAU * k / (segments * 2)
            phi1 = TAU * (k + 1) / (segments * 2)
            def point(theta, phi):
                return (
                    radius * math.sin(theta) * math.cos(phi),
                    radius * math.sin(theta) * math.sin(phi),
                    radius * math.cos(theta),
                )
            pts = [point(theta0, phi0), point(theta0, phi1), point(theta1, phi1), point(theta1, phi0)]
            normals = [_unit(p) for p in pts]
            mesh.face(pts, normals)
    return mesh
