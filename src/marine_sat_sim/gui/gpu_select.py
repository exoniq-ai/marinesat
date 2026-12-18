"""Choose the high-performance Direct3D adapter for the Qt Quick 3D view. Presentation only.

Measured root cause (outputs/motion_ux_20261027/probe_adapter_*): on a hybrid workstation Qt's
D3D11 backend took DXGI adapter 0 (integrated Intel UHD P630) and the STANDARD scene was
GPU bound at ~34 FPS; the same scene on the discrete NVIDIA Quadro P2200 (adapter 1) ran at
~62 FPS. This module enumerates DXGI adapters (same order Qt uses) and sets
QT_D3D_ADAPTER_INDEX to the hardware adapter with the most dedicated video memory.
No system or driver setting is changed; only this process's environment.
An explicit QT_D3D_ADAPTER_INDEX, or MARINESAT_GPU=default, is always respected.
"""
from __future__ import annotations
import os
import sys

SELECTED = None  # (index, description, dedicated_mb) or None


def enumerate_adapters():
    """[(index, description, vendor_id, dedicated_bytes, software)] via DXGI; [] elsewhere."""
    if sys.platform != 'win32':
        return []
    import ctypes
    from ctypes import wintypes

    class GUID(ctypes.Structure):
        _fields_ = [('Data1', ctypes.c_uint32), ('Data2', ctypes.c_uint16), ('Data3', ctypes.c_uint16), ('Data4', ctypes.c_ubyte*8)]

    class LUID(ctypes.Structure):
        _fields_ = [('LowPart', wintypes.DWORD), ('HighPart', wintypes.LONG)]

    class DESC1(ctypes.Structure):
        _fields_ = [('Description', ctypes.c_wchar*128), ('VendorId', ctypes.c_uint), ('DeviceId', ctypes.c_uint),
                    ('SubSysId', ctypes.c_uint), ('Revision', ctypes.c_uint), ('DedicatedVideoMemory', ctypes.c_size_t),
                    ('DedicatedSystemMemory', ctypes.c_size_t), ('SharedSystemMemory', ctypes.c_size_t),
                    ('AdapterLuid', LUID), ('Flags', ctypes.c_uint)]
    iid = GUID(0x770aae78, 0xf26f, 0x4dba, (ctypes.c_ubyte*8)(0xa8, 0x29, 0x25, 0x3c, 0x83, 0xd1, 0xb3, 0x87))
    factory = ctypes.c_void_p()
    dxgi = ctypes.WinDLL('dxgi')
    if dxgi.CreateDXGIFactory1(ctypes.byref(iid), ctypes.byref(factory)) != 0 or not factory:
        return []

    def method(obj, index, restype, *argtypes):
        vtable = ctypes.cast(ctypes.cast(obj, ctypes.POINTER(ctypes.c_void_p))[0], ctypes.POINTER(ctypes.c_void_p))
        return ctypes.WINFUNCTYPE(restype, ctypes.c_void_p, *argtypes)(vtable[index])
    adapters = []
    try:
        enum1 = method(factory, 12, ctypes.c_long, ctypes.c_uint, ctypes.POINTER(ctypes.c_void_p))
        for i in range(16):
            adapter = ctypes.c_void_p()
            if enum1(factory, i, ctypes.byref(adapter)) != 0 or not adapter:
                break
            try:
                desc = DESC1()
                if method(adapter, 10, ctypes.c_long, ctypes.POINTER(DESC1))(adapter, ctypes.byref(desc)) == 0:
                    adapters.append((i, desc.Description, int(desc.VendorId), int(desc.DedicatedVideoMemory), bool(desc.Flags & 2)))
            finally:
                method(adapter, 2, ctypes.c_ulong)(adapter)
    finally:
        method(factory, 2, ctypes.c_ulong)(factory)
    return adapters


def select_high_performance_adapter():
    """Set QT_D3D_ADAPTER_INDEX once, before the first Qt Quick window is created."""
    global SELECTED
    if SELECTED is not None or 'QT_D3D_ADAPTER_INDEX' in os.environ or os.environ.get('MARINESAT_GPU') == 'default':
        return SELECTED
    try:
        hardware = [a for a in enumerate_adapters() if not a[4]]
    except Exception:
        hardware = []
    if len(hardware) < 2:
        SELECTED = False; return SELECTED
    best = max(hardware, key=lambda a: a[3])
    if best[0] != hardware[0][0] and best[3] > hardware[0][3]:
        os.environ['QT_D3D_ADAPTER_INDEX'] = str(best[0])
        SELECTED = (best[0], best[1], best[3]//(1024*1024))
    else:
        SELECTED = False
    return SELECTED


def describe():
    if SELECTED:
        return f'3D view uses DXGI adapter {SELECTED[0]}: {SELECTED[1]} ({SELECTED[2]} MB dedicated)'
    if 'QT_D3D_ADAPTER_INDEX' in os.environ:
        return f'3D view adapter set by QT_D3D_ADAPTER_INDEX={os.environ["QT_D3D_ADAPTER_INDEX"]}'
    return '3D view uses the default adapter'
