import socket
from types import SimpleNamespace
import pytest
from marine_sat_sim.visualization.runtime_transport import RuntimeListener,handshake,runtime_status
from marine_sat_sim.visualization.runtime_startup import RuntimeStartup,desktop_target


def test_status_is_separate_from_handshake():
    state=dict(pid=123,scene_ready=False,renderer_accepting_state=False,map_name='MarineSatViz')
    server=RuntimeListener(lambda _:None,port=0,status_provider=lambda:state.copy()).start()
    try:
        with socket.create_connection(('127.0.0.1',server.port),timeout=1) as conn:
            assert not handshake(conn)['scene_ready']
            state.update(scene_ready=True,renderer_accepting_state=True)
            assert runtime_status(conn)['renderer_accepting_state']
    finally:server.close()


def test_handshake_without_window_is_not_ready():
    closed=[];sock=SimpleNamespace(close=lambda:closed.append(True))
    job=RuntimeStartup(dict(require_desktop=True),connect=lambda:sock,existing=lambda:True,
        desktop=lambda s,p:None,timeout_s=.01).start()
    assert job.done.wait(2)
    assert 'desktop visualization window unavailable' in job.error and job.visual_target is None
    assert closed and not job.process.owned


def test_verified_external_window_keeps_external_ownership():
    sock=SimpleNamespace(close=lambda:None)
    target=dict(status=dict(pid=123),window=dict(hwnd=456))
    job=RuntimeStartup(dict(require_desktop=True),connect=lambda:sock,desktop=lambda s,p:target).start()
    assert job.done.wait(2) and not job.error
    assert job.process.pid==123 and not job.process.owned and job.phase=='PRESENTABLE'


@pytest.mark.parametrize('field,value',[('pid',321),('map_name','WrongMap'),('error','failed scene')])
def test_wrong_runtime_identity_or_scene_rejected(monkeypatch,field,value):
    from marine_sat_sim.visualization import runtime_startup
    status=dict(pid=123,map_name='MarineSatViz',scene_ready=True,renderer_accepting_state=True)
    status[field]=value
    monkeypatch.setattr(runtime_startup,'runtime_status',lambda s:status)
    with pytest.raises(RuntimeError):desktop_target(None,SimpleNamespace(pid=123,owned=True))


def test_desktop_launcher_visible_and_managed():
    from pathlib import Path
    root=Path(__file__).resolve().parents[1]
    text=(root/'launch_unreal_d.ps1').read_text(encoding='utf-8')
    assert "$style = if ($commandlet) { 'Hidden' } else { 'Normal' }" in text
    assert '-ExecCmds=' in text and '-ExecutePythonScript=' in text


def test_stale_render_tick_cannot_be_visual_ready():
    from marine_sat_sim.visualization.runtime_startup import scene_is_ready
    status=dict(map_name='MarineSatViz',scene_ready=True,renderer_accepting_state=True,heartbeat_age_s=.1)
    assert scene_is_ready(status)
    status['heartbeat_age_s']=6
    assert not scene_is_ready(status)
    status['heartbeat_age_s']=None
    assert not scene_is_ready(status)


def test_replay_visual_override_does_not_mutate_recorded_configuration(monkeypatch):
    from marine_sat_sim.gui.main import MainWindow
    from marine_sat_sim.application.project import new_project
    from marine_sat_sim.parametric.assembly import from_project
    from marine_sat_sim.application.operator_session import OperatorSession
    from marine_sat_sim.application.vessel_visual_selection import selected_visual
    project=new_project();project.duration_s=.02;config=from_project(project)
    from marine_sat_sim.core.simulation_engine import SimulationEngine
    from marine_sat_sim.parametric.assembly import compile_configuration
    row=SimulationEngine(.002,.02).run(compile_configuration(config))[-1]
    before=config.configuration_hash;sent=[]
    host=SimpleNamespace(project=project,last_row=row,replay=SimpleNamespace(next8_configuration=config),
        session=OperatorSession(),controller=SimpleNamespace(state='READY'),
        unreal_bridge=SimpleNamespace(connected=True,send_state=lambda state,**kw:sent.append(state)),
        _replay_visual_override='visual.vessel.generic-research-unreal-v2')
    MainWindow.send_unreal_state(host)
    assert config.configuration_hash==before
    assert 'visual.vessel.generic-research-unreal-v2' in str(sent[0])
