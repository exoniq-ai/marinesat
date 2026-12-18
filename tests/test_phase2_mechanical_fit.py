"""Phase-2 §34/§35: visual seating, graph attachment and engineering fit are distinct; an adapter ring is not a fit."""
from marine_sat_sim.drive_design import apply as da
from marine_sat_sim.drive_design import mechanical_fit as mf
from marine_sat_sim.drive_design.apply import catalogue


def test_visual_and_semantic_states_never_upgrade_the_mechanical_verdict():
    motors, gears = catalogue()
    m = motors['reference.kollmorgen.kbms-35x01-a']; g = gears['reference.neugart.ple080-i-5']
    fit = mf.assess(m, g, visually_seated=True, semantically_attached=True)
    assert fit['states'] == [mf.VISUALLY_SEATED, mf.SEMANTICALLY_ATTACHED, mf.FIT_UNKNOWN]
    assert fit['verdict'] == mf.FIT_UNKNOWN
    for name in ('bolt pattern', 'shaft diameter', 'keyway', 'bearing load', 'housing clearance', 'thermal clearance',
                 'structural strength', 'cables', 'connectors', 'fasteners', 'service clearance'):
        assert fit['checks'][name].startswith('UNKNOWN'), name
    assert 'visual support only' in fit['checks']['adapter ring']


def test_every_catalogue_pair_is_fit_unknown_without_interface_data():
    motors, gears = catalogue()
    for m in motors.values():
        for g in gears.values():
            assert mf.assess(m, g)['verdict'] == mf.FIT_UNKNOWN


def test_design_record_and_hud_carry_the_fit_label():
    rec = da.design_record('reference.kollmorgen.kbms-35x01-a', 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5', 1.0, None)
    assert rec['mechanical_fit']['az']['verdict'] == mf.FIT_UNKNOWN
    line = da.mechanical_fit_line(rec)
    assert line.startswith(mf.SEMANTICALLY_ATTACHED) and mf.FIT_UNKNOWN in line and 'adapter ring = visual only' in line
    legacy = {k: v for k, v in rec.items() if k != 'mechanical_fit'}
    assert mf.FIT_UNKNOWN in da.mechanical_fit_line(legacy)
