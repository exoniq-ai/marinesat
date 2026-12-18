"""G-058 in the DRIVE DESIGN panel: CANCEL COMPARISON is visible only while BASELINE vs CANDIDATE runs, a cancelled comparison reads
COMPARISON CANCELLED — no result (not 'Comparison failed') and nothing of its runs, nor an older comparison, stands on screen as its result.
The two headless runs are replaced by a run_spec that waits for the cancel token. Qt offscreen; no window opens."""
import threading
import time

from marine_sat_sim.drive_design import apply as da
from marine_sat_sim.drive_design import experiment as ex
from marine_sat_sim.gui.drive_design import COMPARISON_CANCELLED
from test_master_drive_design_gui import _host, qt      # noqa: F401 (qt is a fixture)

KBMS, PLE5 = 'reference.kollmorgen.kbms-35x01-a', 'reference.neugart.ple080-i-5'


def _wait(qt, condition, seconds=10.):
    end = time.monotonic() + seconds
    while not condition() and time.monotonic() < end:
        qt.processEvents(); time.sleep(.01)
    return condition()


def test_cancel_comparison_ends_with_no_result(qt, monkeypatch):
    host, panel = _host(qt)
    da.apply_to_project(host.project, da.design_record(KBMS, KBMS, PLE5, 1.25, None, source='test'))
    started = threading.Event()

    def waiting(spec, record=None, base_project=None, cancel=None):
        started.set()
        while not cancel.is_set():
            time.sleep(.005)
        raise ex.ComparisonCancelled('stopped')
    monkeypatch.setattr(ex, 'run_spec', waiting)
    assert panel.cancel_compare_button.isHidden()
    panel.comparison = dict(spec={})                                       # an older comparison: it must not stand as this one's result
    panel.compare_designs()
    assert started.wait(10) and panel.busy() and not panel.cancel_compare_button.isHidden() and panel.cancel_compare_button.isEnabled()
    panel.cancel()
    assert panel.cancel_compare_button.text() == 'CANCELLING …' and not panel.cancel_compare_button.isEnabled()
    assert _wait(qt, lambda: not panel.busy() and panel.cancel_compare_button.isHidden())
    assert panel.comparison is None and panel.budget.toPlainText().startswith(COMPARISON_CANCELLED)
    assert host.messages[-1] == ('WARNING', COMPARISON_CANCELLED) and not any('Comparison failed' in text for _, text in host.messages)
    assert panel.compare_button.isEnabled() and not ex.comparison_running() and not ex.COMPARISON_CANCEL.is_set()


def test_cancel_without_a_running_comparison_is_refused(qt):
    host, panel = _host(qt)
    try:
        panel.cancel()
    except ValueError as exc:
        assert 'No DRIVE DESIGN comparison is running' in str(exc)
    else:
        raise AssertionError('cancel without a comparison must be refused')
