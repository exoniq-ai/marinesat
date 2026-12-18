"""DRIVE DESIGN panel on the single sizing / capability API (G-030, G-033, G-034): sizing criteria and rank key boxes reach rank() and the design
record, margin cells and sizing labels say ASSUMED-DEPENDENT through sizing.margin_text / sizing_label, the candidate table shows the capability
state of both parts, best_pair ranks by sizing.rank_value and leaves out rows the simulation cannot reach. Qt offscreen; no window opens."""
import pytest

from marine_sat_sim.drive_design import apply as da
from marine_sat_sim.drive_design.capability import STATES
from marine_sat_sim.drive_design.sizing import DEFAULT_CRITERIA, DEFAULT_RANK_BY, RANK_KEYS, SIZING_CRITERIA, margin_text, rank_value, sizing_label
from marine_sat_sim.gui.drive_design import CAPABILITY_COLUMN, RESULT_COLUMN, DriveDesignPanel
from test_master_drive_design_gui import DEMAND, _host, qt      # noqa: F401 (qt is a fixture)

KBMS, PLE5 = 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5'


def test_the_boxes_offer_the_sizing_api_with_its_defaults(qt):
    host, panel = _host(qt)
    assert panel.sizing_settings() == (DEFAULT_CRITERIA, DEFAULT_RANK_BY) == ('CONSERVATIVE', 'torque_margin')
    assert [panel.criteria.itemData(i) for i in range(panel.criteria.count())] == list(SIZING_CRITERIA)
    assert [panel.rank_by.itemData(i) for i in range(panel.rank_by.count())] == list(RANK_KEYS)


def test_criteria_and_rank_key_reach_the_ranking_the_refusal_and_the_record(qt):
    host, panel = _host(qt)
    panel.demands.append(DEMAND); panel.find_drive()
    assert all(e['criteria'] == 'CONSERVATIVE' for a in ('az', 'el') for e in panel.ranking[a])
    assert host.messages[-1][1].endswith('SIZING CRITERIA CONSERVATIVE · RANKED BY torque margin' + panel._demand_source())
    panel.criteria.setCurrentIndex(panel.criteria.findData('STANDARD'))
    assert panel.criteria_changed() and host.messages[-1] == ('WARNING', panel.criteria_text())
    with pytest.raises(ValueError, match='SIZING CRITERIA CHANGED'):
        panel.apply_design()
    panel.rank_by.setCurrentIndex(panel.rank_by.findData('worst')); panel.find_drive()
    assert not panel.criteria_changed() and panel.ranking_criteria == ('STANDARD', 'worst')
    for axis in ('az', 'el'):
        rows = panel.ranking[axis]
        assert all(e['criteria'] == 'STANDARD' for e in rows)
        for a, b in zip(rows, rows[1:]):                    # inside one (executable, result) class: highest rank value first
            if (a['executable'], a['result']) == (b['executable'], b['result']):
                assert rank_value(a, 'worst') >= rank_value(b, 'worst')
    for box, value in ((panel.az_motor, KBMS), (panel.el_motor, KBMS), (panel.gearbox, PLE5)):
        box.setCurrentIndex(box.findData(value))
    panel.apply_design()
    sizing = da.active_record(host.project)['sizing']
    assert sizing['criteria'] == 'STANDARD' and sizing['rank_by'] == 'worst' and sizing['criteria_text'] == SIZING_CRITERIA['STANDARD']['text']


def test_the_table_reads_margins_labels_and_capability_from_the_sizing_api(qt):
    host, panel = _host(qt)
    panel.demands.append(DEMAND); panel.find_drive()
    rows = panel.ranking['az'] + panel.ranking['el']
    assert panel.table.rowCount() == len(rows) and panel.table.columnCount() == CAPABILITY_COLUMN + 1
    for r, e in enumerate(rows):
        assert [panel.table.item(r, c).text() for c in (7, 8, 9)] == [margin_text(e, k) for k in ('torque_margin', 'speed_margin', 'current_margin')]
        result = panel.table.item(r, RESULT_COLUMN)        # the visible word is the locked RT2 text; the ASSUMED-DEPENDENT label is the tooltip's first line
        assert result.text().startswith(sizing_label(e['result'], e['mechanical_fit'], e.get('numerically_valid_historical')))
        assert result.toolTip().startswith(sizing_label(e['result'], e['mechanical_fit'], e.get('numerically_valid_historical'), e.get('assumed_dependent')))
        assert e['motor_capability'] in STATES and e['gearbox_capability'] in STATES
        cap = panel.table.item(r, CAPABILITY_COLUMN).text()
        assert cap.startswith(f"MOTOR {e['motor_capability']} · GEARBOX {e['gearbox_capability']}")
        assert (cap.endswith(e['capability_reasons'][0]) if e['capability_reasons'] else ' — ' not in cap)
    shown = [(r, c) for r, e in enumerate(rows) for c, k in ((7, 'torque_margin'), (8, 'speed_margin'), (9, 'current_margin'))
             if e[k] is not None and str((e.get('margin_status') or {}).get(k, '')).startswith('ASSUMED-DEPENDENT')]
    assert shown, 'the library holds ASSUMED-dependent margins (G-033: assumed bus voltages)'
    assert all('(ASSUMED-DEPENDENT' in panel.table.item(r, c).text() for r, c in shown)


def _row(axis, motor, torque=2., speed=2., current=2., result='PASS', reachable=True):
    return dict(axis=axis, motor=motor, gearbox='g1', executable=True, result=result, torque_margin=torque, speed_margin=speed, current_margin=current,
                gating_margins=['torque_margin', 'speed_margin', 'current_margin'], simulation_reachable=reachable)


def test_best_pair_ranks_by_rank_value_and_leaves_out_unreachable_rows():
    ranking = {a: [_row(a, 'm1', torque=3., speed=1.2), _row(a, 'm2', torque=2., speed=5.)] for a in ('az', 'el')}
    assert DriveDesignPanel.best_pair(ranking)['az']['motor'] == 'm1'                          # default: the torque margin (the historical order)
    assert DriveDesignPanel.best_pair(ranking, 'speed_margin')['az']['motor'] == 'm2'
    assert DriveDesignPanel.best_pair(ranking, 'worst')['az']['motor'] == 'm2'                 # m1 worst 1.2 < m2 worst 2.0
    unreachable = {a: [_row(a, 'm1', torque=3., reachable=False), _row(a, 'm2')] for a in ('az', 'el')}
    assert DriveDesignPanel.best_pair(unreachable)['az']['motor'] == 'm2'
    assert DriveDesignPanel.best_pair({a: [_row(a, 'm1', reachable=False)] for a in ('az', 'el')}) is None
