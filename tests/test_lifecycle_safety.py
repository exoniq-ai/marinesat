"""Failure/recovery contracts; scientific equations are not replaced."""
from types import SimpleNamespace
import pytest
from marine_sat_sim.application.project import new_project, save_project, load_project
from marine_sat_sim.application.service import SimulationController
from marine_sat_sim.gui.main import MainWindow
from marine_sat_sim.gui.errors import explanation


def test_failed_atomic_save_preserves_existing_project(tmp_path, monkeypatch):
    import marine_sat_sim.application.project as module
    path=tmp_path/'project.msatproj';p=new_project();save_project(p,path)
    before=path.read_bytes();p.name='Unsaved edit'
    def fail(*args):raise PermissionError('locked destination')
    monkeypatch.setattr(module.os,'replace',fail)
    with pytest.raises(PermissionError):save_project(p,path)
    assert path.read_bytes()==before and not list(tmp_path.glob('*.tmp'))
    assert load_project(path).name!='Unsaved edit'


def test_worker_io_failure_then_reset_and_success(tmp_path):
    blocker=tmp_path/'file';blocker.write_text('not a directory')
    controller=SimulationController(blocker);p=new_project();p.duration_s=.04
    controller.start(p);controller.thread.join(60)
    assert not controller.thread.is_alive() and controller.state=='ERROR'
    assert controller.error
    controller.reset();controller.output_root=tmp_path/'good'
    controller.start(p);controller.thread.join(60)
    assert not controller.thread.is_alive() and controller.state=='COMPLETED'
    assert (controller.run_folder/'results.csv').is_file()


def test_thread_start_failure_is_recoverable(tmp_path,monkeypatch):
    import threading
    from marine_sat_sim.engineering.importer import import_project
    configuration=import_project(new_project())
    c=SimulationController(tmp_path)
    original=threading.Thread.start
    def fail(self):
        if self.name=='MarineSatPhysics':raise RuntimeError('thread allocation failed')
        return original(self)
    with monkeypatch.context() as patch:
        patch.setattr(threading.Thread,'start',fail)
        with pytest.raises(RuntimeError):c.start_configuration(configuration)
    assert c.state=='ERROR' and 'allocation failed' in c.error
    c.reset();assert c.state=='READY'


@pytest.mark.parametrize('state',['RUNNING','PAUSED','STOPPING'])
def test_configuration_guard_in_all_active_states(state,tmp_path):
    c=SimulationController(tmp_path);c.state=state
    view=SimpleNamespace(controller=c,replay=None)
    view.busy_reason=lambda:MainWindow.busy_reason(view)
    view.require_idle=lambda:MainWindow.require_idle(view)
    with pytest.raises(ValueError,match='Stop'):MainWindow.require_editable(view)


def test_terminal_state_cannot_hide_live_worker(tmp_path):
    c=SimulationController(tmp_path);c.state='ERROR'
    c.thread=SimpleNamespace(is_alive=lambda:True)
    assert MainWindow.busy_reason(SimpleNamespace(controller=c))


@pytest.mark.parametrize('error',[RuntimeError('Traceback secret implementation'),PermissionError('secret path'),
    FileNotFoundError('private path'),OSError('private destination')])
def test_primary_error_hides_technical_payload(error):
    reason,recovery=explanation(error)
    assert str(error) not in reason and recovery


def test_empty_validation_error_has_readable_fallback():
    reason,recovery=explanation(ValueError())
    assert reason and recovery


def test_ipc_initialization_failure_is_recoverable(tmp_path,monkeypatch):
    import marine_sat_sim.application.service as service
    from marine_sat_sim.engineering.importer import import_project
    c=SimulationController(tmp_path);configuration=import_project(new_project())
    def fail():raise OSError('IPC initialization unavailable')
    monkeypatch.setattr(service.multiprocessing,'get_context',lambda *a:SimpleNamespace(Event=fail))
    with pytest.raises(OSError):c.start_configuration(configuration)
    assert c.state=='ERROR' and 'IPC initialization' in c.error
    c.reset();assert c.state=='READY'


def test_supervisor_queue_failure_is_recoverable(tmp_path,monkeypatch):
    import marine_sat_sim.application.service as service
    c=SimulationController(tmp_path);c.state='RUNNING'
    def fail():raise OSError('IPC queue unavailable')
    monkeypatch.setattr(service.multiprocessing,'get_context',lambda *a:SimpleNamespace(Queue=fail))
    c._execute(None)
    assert c.state=='ERROR' and 'queue unavailable' in c.error
    c.reset();assert c.state=='READY'
