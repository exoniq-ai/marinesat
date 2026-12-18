"""Nonblocking launcher/handshake. Only a process created here may be stopped."""
import socket
import subprocess
import threading
import time
from .runtime_transport import handshake,runtime_status
from .unreal_launcher import start_owned,OwnedProcess

_START_LOCK=threading.Lock()


def scene_is_ready(status):
    if status.get('error'):raise RuntimeError('Renderer error: '+status['error'])
    if status.get('map_name')!='MarineSatViz':raise RuntimeError('Wrong runtime map: '+str(status.get('map_name')))
    age=status.get('heartbeat_age_s')
    return bool(status.get('scene_ready') and status.get('renderer_accepting_state') and
                isinstance(age,(int,float)) and 0<=age<5)


def desktop_target(sock,process):
    from .desktop_window import windows_for_pid,verify_visualizer_pid
    status=runtime_status(sock)
    pid=status.get('pid')
    if not isinstance(pid,int) or pid<=0:raise RuntimeError('Runtime has no desktop PID; restart the outdated runtime')
    if process.owned and process.pid!=pid:raise RuntimeError('Owned process and handshake PID disagree')
    if not scene_is_ready(status):return None
    executable=verify_visualizer_pid(pid)
    windows=[w for w in windows_for_pid(pid) if w['minimized'] or (w['width']>=320 and w['height']>=200)]
    if not windows:return None
    return dict(status=status,window=max(windows,key=lambda w:w['width']*w['height']),executable=executable)


def connect_ready(host='127.0.0.1',port=17890):
    sock=socket.create_connection((host,port),timeout=.3)
    try:handshake(sock)
    except Exception:sock.close();raise
    return sock


def editor_running():
    result=subprocess.run(['tasklist','/FI','IMAGENAME eq UnrealEditor.exe','/NH'],
                          capture_output=True,text=True,timeout=5)
    return 'UnrealEditor.exe' in result.stdout


class RuntimeStartup:
    def __init__(self,plan,launch=start_owned,connect=connect_ready,existing=editor_running,timeout_s=420,desktop=desktop_target):
        self.plan=plan;self.launch=launch;self.connect=connect;self.existing=existing;self.timeout_s=timeout_s
        self.done=threading.Event();self.cancelled=threading.Event()
        self.process=None;self.socket=None;self.error=None;self.thread=None
        self.claimed=False;self._cleaned=False;self._cleanup_lock=threading.Lock()
        self.desktop=desktop;self.visual_target=None;self.phase='STARTING'

    def start(self):
        if self.thread is not None:raise RuntimeError('Startup already requested')
        self.thread=threading.Thread(target=self._run,name='MarineSat Unreal startup',daemon=True)
        self.thread.start();return self

    def cancel(self):
        self.cancelled.set()
        if self.done.is_set() and not self.claimed:
            threading.Thread(target=self._cleanup,daemon=True).start()

    def _cleanup(self):
        with self._cleanup_lock:
            if self._cleaned:return
            self._cleaned=True
            if self.socket:self.socket.close();self.socket=None
            if self.process and self.process.owned:self.process.stop()

    def _run(self):
        try:
            # Serializes check/spawn in this application; an existing external
            # editor is never terminated or replaced to acquire the port.
            with _START_LOCK:
                if self.cancelled.is_set():raise RuntimeError('Startup cancelled')
                try:self.socket=self.connect()
                except (OSError,ValueError):pass
                if self.socket is not None:self.process=OwnedProcess(0,owned=False)
                else:
                    if self.existing():raise RuntimeError('An external Unreal Editor is running without a ready MarineSat handshake; no duplicate launched. Use Developer Mode or close that editor yourself.')
                    self.process=self.launch(self.plan)
            deadline=time.monotonic()+self.timeout_s
            while self.socket is None:
                if self.cancelled.is_set():raise RuntimeError('Startup cancelled')
                if not self.process.alive():raise RuntimeError('Owned Unreal process exited before handshake')
                log_path=getattr(self.process,'log_path',None)
                if log_path:
                    try:
                        with open(log_path,'rb') as stream:
                            stream.seek(0,2);stream.seek(max(0,stream.tell()-32768));tail=stream.read().decode('utf-8',errors='replace')
                        failures=[line for line in tail.splitlines() if 'MARINESAT_STARTUP_ERROR:' in line]
                        if failures:raise RuntimeError(failures[-1]+' | Log: '+log_path)
                    except OSError:pass
                if time.monotonic()>deadline:raise TimeoutError('MarineSat handshake timed out; inspect D:/MarineSat_Unreal/Logs')
                try:self.socket=self.connect()
                except (OSError,ValueError):self.cancelled.wait(.2)
            if self.cancelled.is_set():raise RuntimeError('Startup cancelled')
            self.phase='CONNECTED'
            if self.plan.get('require_desktop'):
                while self.visual_target is None:
                    if self.cancelled.is_set():raise RuntimeError('Startup cancelled')
                    self.visual_target=self.desktop(self.socket,self.process)
                    if self.visual_target is not None:
                        if not self.process.owned:self.process.pid=self.visual_target['status']['pid']
                        break
                    if time.monotonic()>deadline:raise TimeoutError('CONNECTED but scene/desktop visualization window unavailable')
                    self.cancelled.wait(.2)
            self.phase='PRESENTABLE'
        except Exception as exc:
            self.error=str(exc)
            self._cleanup()
        finally:
            self.done.set()
            if self.cancelled.is_set() and not self.claimed:self._cleanup()
