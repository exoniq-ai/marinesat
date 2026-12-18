"""MarineSat-owned Unreal process. Development editor launch is not a package.

Only the PID this module starts is eligible to be stopped. An editor the
operator opened independently is left alone.
"""
from __future__ import annotations
import os
import subprocess
from pathlib import Path

UNREAL_ROOT = Path(r'D:\MarineSat_Unreal')
HOST = '127.0.0.1'
PORT = 17890


def d_drive_environment():
    root = str(UNREAL_ROOT)
    return {
        'TEMP': str(UNREAL_ROOT / 'Cache' / 'Temp'),
        'TMP': str(UNREAL_ROOT / 'Cache' / 'Temp'),
        'UE-LocalDataCachePath': str(UNREAL_ROOT / 'DerivedDataCache'),
        'UE-ZenDataPath': str(UNREAL_ROOT / 'DerivedDataCache' / 'Zen'),
        'PYTHONPYCACHEPREFIX': str(UNREAL_ROOT / 'Cache' / 'Python'),
        'PIP_CACHE_DIR': str(UNREAL_ROOT / 'Cache' / 'Pip'),
        'MARINESAT_BRIDGE_HOST': HOST,
    }


def runtime_mode(root: Path = UNREAL_ROOT):
    packaged = root / 'Builds' / 'Windows' / 'MarineSatVisualizer.exe'
    if packaged.is_file():
        return 'PACKAGED', packaged
    editor = root / 'Engine' / 'UE_5.8' / 'Engine' / 'Binaries' / 'Win64' / 'UnrealEditor.exe'
    project = root / 'Projects' / 'MarineSatVisualizer' / 'MarineSatVisualizer.uproject'
    return 'DEVELOPMENT', editor if editor.is_file() and project.is_file() else None


def launch_plan(script_root: Path, window_mode: str = 'WINDOWED'):
    """Arguments for launch_unreal_d.ps1. Does not start a process."""
    if window_mode not in ('WINDOWED', 'BORDERLESS', 'FULLSCREEN'):
        raise ValueError('Unsupported window mode')
    mode, target = runtime_mode()
    script = Path(script_root) / 'launch_unreal_d.ps1'
    env = d_drive_environment()
    if mode == 'PACKAGED':
        return dict(
            mode='PACKAGED', executable=str(target), arguments=['-d3d11', '-windowed'],
            env=env, script=None, host=HOST, port=PORT, owns_process=True,require_desktop=True)
    if target is None or not script.is_file():
        raise FileNotFoundError('Unreal engine/project not found on D:.')
    return dict(
        mode='DEVELOPMENT', executable='powershell',
        arguments=['-NoProfile', '-File', str(script), '-D3D11', '-ManagedRuntime', '-WindowMode', window_mode],
        env=env, script=str(script), host=HOST, port=PORT, owns_process=True,require_desktop=True)


class OwnedProcess:
    def __init__(self, pid, owned=True):
        self.pid = int(pid)
        self.owned = bool(owned)

    def alive(self):
        if os.name != 'nt':
            try:
                os.kill(self.pid, 0)
            except OSError:
                return False
            return True
        import ctypes
        handle = ctypes.windll.kernel32.OpenProcess(0x1000, False, self.pid)
        if not handle:
            return False
        ctypes.windll.kernel32.CloseHandle(handle)
        return True

    def stop(self):
        if not self.owned:
            return False
        if os.name == 'nt':
            subprocess.run(['taskkill', '/PID', str(self.pid), '/T', '/F'],
                           check=False, capture_output=True)
        else:
            try:
                os.kill(self.pid, 15)
            except OSError:
                return False
        return True


def parse_editor_pid(text: str):
    """Read the PID column printed by launch_unreal_d.ps1."""
    for line in text.splitlines():
        parts = line.split()
        if len(parts) >= 2 and parts[0].isdigit() and 'd_drive_' in line:
            return int(parts[0])
    return None


def start_owned(plan):
    """Start the planned process and return only the visualization PID."""
    env = os.environ.copy()
    env.update(plan['env'])
    if plan['mode'] == 'PACKAGED':
        process = subprocess.Popen([plan['executable'], *plan['arguments']], env=env)
        return OwnedProcess(process.pid, owned=True)
    completed = subprocess.run(
        [plan['executable'], *plan['arguments']],
        env=env, capture_output=True, text=True, check=False)
    output = (completed.stdout or '') + '\n' + (completed.stderr or '')
    if completed.returncode != 0:
        raise RuntimeError(output.strip() or 'Unreal launch failed')
    pid = parse_editor_pid(output)
    if pid is None:
        raise RuntimeError('Unreal launch did not report a process id')
    process=OwnedProcess(pid, owned=True)
    import re
    match=re.search(r'D:\\MarineSat_Unreal\\Logs\\d_drive_[\d_]+\.log',output)
    process.log_path=match.group(0) if match else None
    return process
