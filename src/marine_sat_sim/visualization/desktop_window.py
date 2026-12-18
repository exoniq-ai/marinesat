"""Windows desktop presentation for a verified visualization PID; no embedding.

This is application lifecycle code, not scientific code. Never uses window-title
guessing to select another process or kills external processes.
"""
import ctypes
from ctypes import wintypes
import os


def verify_visualizer_pid(pid):
    kernel=ctypes.WinDLL('kernel32',use_last_error=True)
    kernel.OpenProcess.argtypes=[wintypes.DWORD,wintypes.BOOL,wintypes.DWORD];kernel.OpenProcess.restype=wintypes.HANDLE
    kernel.QueryFullProcessImageNameW.argtypes=[wintypes.HANDLE,wintypes.DWORD,wintypes.LPWSTR,ctypes.POINTER(wintypes.DWORD)]
    kernel.CloseHandle.argtypes=[wintypes.HANDLE]
    handle=kernel.OpenProcess(0x1000,False,pid)
    if not handle:raise RuntimeError('Visualization PID is not accessible')
    try:
        buffer=ctypes.create_unicode_buffer(32768);size=wintypes.DWORD(len(buffer))
        if not kernel.QueryFullProcessImageNameW(handle,0,buffer,ctypes.byref(size)):
            raise RuntimeError('Cannot verify visualization executable')
        allowed={r'd:\marinesat_unreal\engine\ue_5.8\engine\binaries\win64\unrealeditor.exe',
                 r'd:\marinesat_unreal\builds\windows\marinesatvisualizer.exe'}
        if buffer.value.lower() not in allowed:raise RuntimeError('Handshake PID is not the configured visualization executable')
        return buffer.value
    finally:kernel.CloseHandle(handle)


def windows_for_pid(pid):
    if os.name!='nt':raise RuntimeError('Desktop presentation requires Windows')
    user=ctypes.WinDLL('user32',use_last_error=True)
    callback_type=ctypes.WINFUNCTYPE(wintypes.BOOL,wintypes.HWND,wintypes.LPARAM)
    user.EnumWindows.argtypes=[callback_type,wintypes.LPARAM]
    user.GetWindowThreadProcessId.argtypes=[wintypes.HWND,ctypes.POINTER(wintypes.DWORD)]
    user.GetWindowTextLengthW.argtypes=[wintypes.HWND]
    user.GetWindowTextW.argtypes=[wintypes.HWND,wintypes.LPWSTR,ctypes.c_int]
    user.IsWindowVisible.argtypes=[wintypes.HWND];user.IsIconic.argtypes=[wintypes.HWND]
    user.GetClientRect.argtypes=[wintypes.HWND,ctypes.POINTER(wintypes.RECT)]
    user.GetWindow.argtypes=[wintypes.HWND,wintypes.UINT];user.GetWindow.restype=wintypes.HWND
    found=[]
    @callback_type
    def visit(hwnd,_):
        actual=wintypes.DWORD();user.GetWindowThreadProcessId(hwnd,ctypes.byref(actual))
        if actual.value!=pid or user.GetWindow(hwnd,4):return True  # ownerless top-level target
        length=user.GetWindowTextLengthW(hwnd)
        if length<=0:return True
        title=ctypes.create_unicode_buffer(length+1);user.GetWindowTextW(hwnd,title,length+1)
        rect=wintypes.RECT();user.GetClientRect(hwnd,ctypes.byref(rect))
        found.append(dict(pid=pid,hwnd=int(hwnd),title=title.value,visible=bool(user.IsWindowVisible(hwnd)),
            minimized=bool(user.IsIconic(hwnd)),width=rect.right-rect.left,height=rect.bottom-rect.top))
        return True
    user.EnumWindows(visit,0)
    return found


def present_window(pid):
    verify_visualizer_pid(pid)
    windows=[w for w in windows_for_pid(pid) if w['minimized'] or (w['width']>=320 and w['height']>=200)]
    if not windows:raise RuntimeError(f'CONNECTED but no usable desktop window for visualization PID {pid}')
    target=max(windows,key=lambda w:w['width']*w['height'])
    user=ctypes.WinDLL('user32',use_last_error=True)
    user.ShowWindow.argtypes=[wintypes.HWND,ctypes.c_int]
    user.SetForegroundWindow.argtypes=[wintypes.HWND];user.SetForegroundWindow.restype=wintypes.BOOL
    user.GetForegroundWindow.restype=wintypes.HWND
    user.ShowWindow(target['hwnd'],9)  # restore hidden/minimized editor
    user.SetForegroundWindow(target['hwnd'])
    target=next((w for w in windows_for_pid(pid) if w['hwnd']==target['hwnd']),target)
    target['foreground']=int(user.GetForegroundWindow() or 0)==target['hwnd']
    if not target['visible'] or target['minimized'] or target['width']<320 or target['height']<200:
        raise RuntimeError('Visualization window could not be made usable and visible')
    # Foreground requests may be denied by Windows; report rather than claim success.
    if not target['foreground']:raise RuntimeError('Visualization is visible, but Windows denied foreground focus; click View in Unreal again')
    return target
