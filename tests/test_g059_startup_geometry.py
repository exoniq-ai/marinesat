"""G-059: the start-up speed-up of antenna_geometry.Mesh.revolve / face must not change a single number of the bench meshes.

The digest below was taken from the code BEFORE the change (outputs/master_completion/gui_acceptance/startup_perf/geometry_before.json)
over engineering_bench.structure() meshes and every hardware(role) mesh: vertices, triangles and normals in order."""
import hashlib
import struct

BEFORE = '0a61969aff21b95477f92b1621ed8db23de1ff0d821ca2706d4ebe908ac534a6'


def _digest():
    from marine_sat_sim.visualization import engineering_bench as eb
    s = eb.structure(); h = hashlib.sha256()
    for key in sorted(s.meshes, key=repr):
        m = s.meshes[key]
        h.update(repr(key).encode())
        for v in m.vertices:
            h.update(struct.pack('<3d', *v))
        for t in m.triangles:
            h.update(struct.pack('<3q', *t))
        for n in m.normals:
            h.update(struct.pack('<3d', *n))
    for role in eb.ORIGINS:
        data = eb.hardware(role)
        h.update(role.encode())
        for material in sorted(data):
            v, t, n = data[material]
            h.update(material.encode()); h.update(repr((v, t, n)).encode())
    return h.hexdigest()


def test_bench_meshes_are_bit_identical_to_the_code_before_the_speed_up():
    assert _digest() == BEFORE


def test_face_without_normals_still_gets_the_flat_normal():
    from marine_sat_sim.visualization.antenna_geometry import Mesh
    m = Mesh(); m.face([(0, 0, 0), (1, 0, 0), (1, 1, 0), (0, 1, 0)])
    assert m.normals == [(0.0, 0.0, 1.0)]*4 and m.triangles == [(0, 1, 2), (0, 2, 3)]
    m.face([(0, 0, 0), (1, 0, 0), (1, 1, 0)], [])                    # an empty list falls back too, as before
    assert m.normals[-3:] == [(0.0, 0.0, 1.0)]*3
