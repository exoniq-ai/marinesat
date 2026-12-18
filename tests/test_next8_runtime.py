import socket
import threading
import time
from types import SimpleNamespace
import pytest
from marine_sat_sim.visualization.runtime_transport import RuntimeListener,handshake
from marine_sat_sim.visualization.runtime_startup import RuntimeStartup


def test_listener_handshake_reconnect_cleanup():
    messages=[];server=RuntimeListener(messages.append,port=0).start()
    thread=server.thread
    assert server.start().thread is thread
    for _ in range(2):
        with socket.create_connection(('127.0.0.1',server.port),timeout=1) as conn:
            assert handshake(conn)['type']=='marinesat.ready'
            conn.sendall(b'{"schema_version":1,"test":true}\n')
    deadline=time.monotonic()+2
    while len(messages)<2 and time.monotonic()<deadline:time.sleep(.01)
    server.close()
    assert len(messages)==2 and not thread.is_alive()


def test_nonblocking_start_and_owned_cleanup():
    gate=threading.Event();stopped=[]
    process=SimpleNamespace(owned=True,pid=1,alive=lambda:True,stop=lambda:stopped.append(1))
    def launch(plan):gate.wait(2);return process
    def unavailable():raise ConnectionRefusedError()
    job=RuntimeStartup({},launch=launch,connect=unavailable,existing=lambda:False)
    start=time.monotonic();job.start()
    assert time.monotonic()-start<.1 and not job.done.is_set()
    with pytest.raises(RuntimeError):job.start()
    job.cancel();gate.set()
    assert job.done.wait(2) and stopped==[1]


def test_external_process_is_not_launched_or_killed():
    calls=[]
    def unavailable():raise ConnectionRefusedError()
    job=RuntimeStartup({},launch=lambda _:calls.append('launch'),connect=unavailable,existing=lambda:True).start()
    assert job.done.wait(2)
    assert not calls and 'external Unreal' in job.error


def test_ready_external_runtime_is_not_owned():
    sock=SimpleNamespace(close=lambda:None)
    job=RuntimeStartup({},connect=lambda:sock,launch=lambda _:pytest.fail('duplicate launch'),existing=lambda:True).start()
    assert job.done.wait(2) and not job.process.owned and job.socket is sock


def test_managed_launch_avoids_foreground_runner():
    from pathlib import Path
    from marine_sat_sim.visualization.unreal_launcher import launch_plan
    root=Path(__file__).resolve().parents[1]
    assert '-ManagedRuntime' in launch_plan(root)['arguments']
    script=(root/'launch_unreal_d.ps1').read_text(encoding='utf-8')
    assert '-ExecCmds=' in script and '-ExecutePythonScript=' in script
