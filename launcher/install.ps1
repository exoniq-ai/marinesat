param([switch]$ProjectOnly)
$ErrorActionPreference = 'Stop'
$projectRoot = Split-Path -Parent $PSScriptRoot
$python = Join-Path $projectRoot '.venv\Scripts\python.exe'
$pythonw = Join-Path $projectRoot '.venv\Scripts\pythonw.exe'
$entry = Join-Path $PSScriptRoot 'marinesat.pyw'
if (!(Test-Path -LiteralPath $pythonw)) { throw "MarineSat Python environment missing: $pythonw" }
& $python -X utf8 -c 'import PySide6.QtQuick3D, pyqtgraph, marine_sat_sim.gui.main'
if ($LASTEXITCODE -ne 0) { throw 'MarineSat environment check failed; no shortcut was changed.' }
# IShellLinkW preserves Turkish paths; WScript.Shell on this host transliterates them.
Add-Type -TypeDefinition @"
using System;
using System.Text;
using System.Runtime.InteropServices;
using System.Runtime.InteropServices.ComTypes;
[ComImport, Guid("00021401-0000-0000-C000-000000000046")]
class ShellLinkObject {}
[ComImport, Guid("000214F9-0000-0000-C000-000000000046"), InterfaceType(ComInterfaceType.InterfaceIsIUnknown)]
interface IShellLinkW {
 void GetPath([Out, MarshalAs(UnmanagedType.LPWStr)] StringBuilder s, int n, IntPtr data, uint flags);
 void GetIDList(out IntPtr p); void SetIDList(IntPtr p);
 void GetDescription([Out, MarshalAs(UnmanagedType.LPWStr)] StringBuilder s, int n);
 void SetDescription([MarshalAs(UnmanagedType.LPWStr)] string s);
 void GetWorkingDirectory([Out, MarshalAs(UnmanagedType.LPWStr)] StringBuilder s, int n);
 void SetWorkingDirectory([MarshalAs(UnmanagedType.LPWStr)] string s);
 void GetArguments([Out, MarshalAs(UnmanagedType.LPWStr)] StringBuilder s, int n);
 void SetArguments([MarshalAs(UnmanagedType.LPWStr)] string s);
 void GetHotkey(out short k); void SetHotkey(short k);
 void GetShowCmd(out int c); void SetShowCmd(int c);
 void GetIconLocation([Out, MarshalAs(UnmanagedType.LPWStr)] StringBuilder s, int n, out int i);
 void SetIconLocation([MarshalAs(UnmanagedType.LPWStr)] string s, int i);
 void SetRelativePath([MarshalAs(UnmanagedType.LPWStr)] string s, uint r);
 void Resolve(IntPtr hwnd, uint flags);
 void SetPath([MarshalAs(UnmanagedType.LPWStr)] string s);
}
public static class MarineSatShortcut {
 public static string[] Read(string path) {
  var obj=new ShellLinkObject();
  try {
   ((IPersistFile)obj).Load(path,0); var link=(IShellLinkW)obj;
   var target=new StringBuilder(32768); var args=new StringBuilder(32768); var wd=new StringBuilder(32768);
   link.GetPath(target,target.Capacity,IntPtr.Zero,4); link.GetArguments(args,args.Capacity); link.GetWorkingDirectory(wd,wd.Capacity);
   return new string[]{target.ToString(),args.ToString(),wd.ToString()};
  } finally { Marshal.FinalReleaseComObject(obj); }
 }
 public static void Write(string path,string target,string args,string wd,string icon) {
  var obj=new ShellLinkObject();
  try {
   var link=(IShellLinkW)obj; link.SetPath(target); link.SetArguments(args); link.SetWorkingDirectory(wd);
   link.SetDescription("MarineSat Engineering Simulator - development environment"); link.SetIconLocation(icon,0); link.SetShowCmd(1);
   ((IPersistFile)obj).Save(path,true);
  } finally { Marshal.FinalReleaseComObject(obj); }
 }
}
"@
$desktop = if ($ProjectOnly) { $PSScriptRoot } else { [Environment]::GetFolderPath('DesktopDirectory') }
$shortcutPath = Join-Path $desktop 'MarineSat Engineering Simulator.lnk'
if ((Test-Path -LiteralPath $shortcutPath) -and ([MarineSatShortcut]::Read($shortcutPath)[1] -notlike '*marinesat.pyw*')) {
    throw "Unrelated shortcut preserved: $shortcutPath"
}
$arguments = '-X utf8 "' + $entry + '"'
[MarineSatShortcut]::Write($shortcutPath,$pythonw,$arguments,$projectRoot,(Join-Path $PSScriptRoot 'MarineSat.ico'))
$actual = [MarineSatShortcut]::Read($shortcutPath)
if ($actual[0] -ne $pythonw -or $actual[1] -ne $arguments -or $actual[2] -ne $projectRoot) { throw 'Shortcut round-trip verification failed.' }
Write-Output "Verified Unicode shortcut: $shortcutPath"
