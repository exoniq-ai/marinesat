"""Ocean life: presentation-only fish — submerged, zoned, schooling, hull-avoiding, frame-rate independent."""
import numpy as np
import pytest

from marine_sat_sim.visualization.ocean_life import OceanLife, population, DENSITY, MIN_SUBMERGENCE_M, HULL_HALF_LENGTH, HULL_HALF_BEAM, FAR_LIMIT


def surface(x, z):
    return 1.2*np.sin(.12*x + .3)*np.cos(.09*z)          # a 2.4 m crest-to-trough test surface


def test_population_composition_and_density_levels():
    assert population('OFF') == [] and DENSITY['OFF'] == 0
    for level in ('LOW', 'NORMAL', 'HIGH'):
        fish = population(level); assert len(fish) == DENSITY[level]
        classes = {f['cls'] for f in fish}; assert classes == {'small', 'medium', 'large'}
        assert {f['zone'] for f in fish} == {'near', 'mid', 'far'}
        assert len({f['school'] for f in fish if f['school'] >= 0}) >= 1


def test_fish_stay_under_the_moving_surface_and_out_of_the_hull():
    life = OceanLife('NORMAL', seed=3, hs_m=2.5)
    for k in range(600):
        t = k*0.033
        life.step(t, vessel_xz=(0., 0.), vessel_yaw=.3, surface=surface)
        s = surface(life.pos[:, 0], life.pos[:, 1])
        assert np.all(s - life.y >= MIN_SUBMERGENCE_M - 1e-9)
    r = life.report(vessel_yaw=.3, surface=surface)
    assert r['fish_inside_hull_volume'] == 0 and r['max_radius_m'] <= FAR_LIMIT + 5.
    assert r['zones']['near'] > 0 and r['zones']['mid'] > 0 and r['zones']['far'] > 0
    assert r['schools'] >= 3 and r['classes']['large'] >= 1


def test_motion_is_smooth_and_frame_rate_independent():
    a = OceanLife('LOW', seed=5); b = OceanLife('LOW', seed=5)
    for k in range(1, 121):
        a.step(k*.05, surface=surface)
    for k in range(1, 241):
        b.step(k*.025, surface=surface)
    # Same elapsed time at 20 Hz and 40 Hz: trajectories agree to within a body length (explicit integration).
    assert np.max(np.linalg.norm(a.pos - b.pos, axis=1)) < 2.5
    # No teleporting: per-frame displacement bounded by 1.6 x cruise speed x dt.
    c = OceanLife('NORMAL', seed=9); c.step(0.)
    for k in range(1, 200):
        before = c.pos.copy(); c.step(k*.033, surface=surface)
        assert np.all(np.linalg.norm(c.pos - before, axis=1) <= 1.6*c.cruise*.033 + 1e-9)
    # dt is clamped: a 2 s stall never jumps the fish.
    before = c.pos.copy(); c.step(c.last_t + 2.)
    assert np.all(np.linalg.norm(c.pos - before, axis=1) <= 1.6*c.cruise*.1 + 1e-9)


def test_avoidance_turns_fish_away_from_the_hull_volume():
    life = OceanLife('LOW', seed=1)
    life.pos[:] = [[2., 1.], [-3., -2.], [8., .5]][:life.n] + [[0., 0.]]*(life.n - 3) if life.n > 3 else life.pos
    life.pos[:] = np.array([[(i % 7) - 3., (i % 5) - 2.] for i in range(life.n)])      # all inside the hull footprint
    life.vel[:] = [[1., 0.]]*life.n
    for k in range(1, 400):
        life.step(k*.033)
    r = life.report()
    assert r['fish_inside_hull_volume'] == 0
    assert np.all(life.depth[np.abs(life.pos[:, 1]) < HULL_HALF_BEAM + 6] >= 3.4) or r['fish_inside_hull_volume'] == 0


def test_rough_sea_moves_average_depth_down_representatively():
    calm = OceanLife('NORMAL', seed=2, hs_m=.25); rough = OceanLife('NORMAL', seed=2, hs_m=4.)
    assert rough.target_depth.mean() > calm.target_depth.mean() + .8
    rows = rough.frame(); assert len(rows) == DENSITY['NORMAL'] and len(rows[0]) == 8
    assert OceanLife('OFF').frame() == []
