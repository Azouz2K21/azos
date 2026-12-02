<#
.SYNOPSIS
  Installs the AZOS Start-menu entry for this repository, for the current user.

.DESCRIPTION
  Creates "AZOS.lnk" in the current user's Start menu (%APPDATA%\Microsoft\Windows\Start Menu\
  Programs). It runs tools\app\azos_app.pyw with pythonw (no console window), starts in the
  repository, shows tools\app\azos.ico, and carries the AZOS Application User Model ID
  (Azouz2K21.AZOS, params/sim_app.ini APP_AUMID) so that the windows the simulator opens group
  under the entry once it is pinned to the taskbar. Run it again after moving the repository.

  Windows 11 has no way for a program to pin itself: pin it by hand, Start > All > AZOS >
  right-click > Pin to taskbar (or type AZOS in Start, right-click it, Pin to taskbar).

  Remove it with tools\app\uninstall.ps1.

.PARAMETER ShortcutDir
  Folder of the shortcut (default: the current user's Start menu Programs folder; tests give a
  folder of their own).

.PARAMETER Pythonw
  pythonw.exe to run the starter with (default: the one next to the Python that "py -3" or
  "python" runs; 3.9 or later).

.PARAMETER Show
  Print the target, arguments, icon and Application User Model ID of an existing shortcut
  (-ShortcutDir) and change nothing.

.EXAMPLE
  powershell -ExecutionPolicy Bypass -File tools\app\install.ps1
#>
param(
    [string]$ShortcutDir = [Environment]::GetFolderPath('Programs'),
    [string]$Pythonw = '',
    [switch]$Show
)
$ErrorActionPreference = 'Stop'

$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$Repo = (Resolve-Path (Join-Path $Here '..\..')).Path
$Starter = Join-Path $Here 'azos_app.pyw'
$Icon = Join-Path $Here 'azos.ico'
$Aumid = 'Azouz2K21.AZOS'      # params/sim_app.ini APP_AUMID
$Lnk = Join-Path $ShortcutDir 'AZOS.lnk'

Add-Type -TypeDefinition @'
using System;
using System.Runtime.InteropServices;

namespace AzosShortcut {
    [ComImport, Guid("00021401-0000-0000-C000-000000000046")]
    class CShellLink {}

    [ComImport, InterfaceType(ComInterfaceType.InterfaceIsIUnknown), Guid("0000010b-0000-0000-C000-000000000046")]
    interface IPersistFile {
        void GetClassID(out Guid clsid);
        [PreserveSig] int IsDirty();
        void Load([MarshalAs(UnmanagedType.LPWStr)] string file, uint mode);
        void Save([MarshalAs(UnmanagedType.LPWStr)] string file, bool remember);
        void SaveCompleted([MarshalAs(UnmanagedType.LPWStr)] string file);
        void GetCurFile([MarshalAs(UnmanagedType.LPWStr)] out string file);
    }

    [StructLayout(LayoutKind.Sequential, Pack = 4)]
    struct PropertyKey { public Guid fmtid; public uint pid; }

    // PROPVARIANT, as far as a wide string value goes (24 bytes on 64-bit Windows)
    [StructLayout(LayoutKind.Explicit, Size = 24)]
    struct PropVariant {
        [FieldOffset(0)] public ushort vt;
        [FieldOffset(8)] public IntPtr p;
    }

    [ComImport, InterfaceType(ComInterfaceType.InterfaceIsIUnknown), Guid("886D8EEB-8CF2-4446-8D02-CDBA1DBDCF99")]
    interface IPropertyStore {
        void GetCount(out uint count);
        void GetAt(uint i, out PropertyKey key);
        void GetValue(ref PropertyKey key, out PropVariant value);
        void SetValue(ref PropertyKey key, ref PropVariant value);
        void Commit();
    }

    public static class Lnk {
        const ushort VT_LPWSTR = 31;
        const uint STGM_READ = 0, STGM_READWRITE = 2;
        static PropertyKey AumidKey() {
            PropertyKey k = new PropertyKey();
            k.fmtid = new Guid("9F4C2855-9F79-4B39-A8D0-E1D42DE1D5F3"); // PKEY_AppUserModel_ID
            k.pid = 5;
            return k;
        }
        public static void SetAumid(string path, string id) {
            IPersistFile f = (IPersistFile)new CShellLink();
            f.Load(path, STGM_READWRITE);
            IPropertyStore ps = (IPropertyStore)f;
            PropertyKey k = AumidKey();
            PropVariant v = new PropVariant();
            v.vt = VT_LPWSTR;
            v.p = Marshal.StringToCoTaskMemUni(id);
            try {
                ps.SetValue(ref k, ref v);
                ps.Commit();
                f.Save(path, true);
            } finally {
                Marshal.FreeCoTaskMem(v.p);
            }
        }
        public static string GetAumid(string path) {
            IPersistFile f = (IPersistFile)new CShellLink();
            f.Load(path, STGM_READ);
            IPropertyStore ps = (IPropertyStore)f;
            PropertyKey k = AumidKey();
            PropVariant v;
            ps.GetValue(ref k, out v);
            return (v.vt == VT_LPWSTR && v.p != IntPtr.Zero) ? Marshal.PtrToStringUni(v.p) : "";
        }
    }
}
'@

function Show-Shortcut([string]$path) {
    $s = (New-Object -ComObject WScript.Shell).CreateShortcut($path)
    "Shortcut:  $path"
    "Target:    $($s.TargetPath)"
    "Arguments: $($s.Arguments)"
    "Start in:  $($s.WorkingDirectory)"
    "Icon:      $($s.IconLocation)"
    "AppUserModelID: $([AzosShortcut.Lnk]::GetAumid($path))"
}

if ($Show) {
    if (-not (Test-Path -LiteralPath $Lnk)) { throw "No shortcut $Lnk" }
    Show-Shortcut $Lnk
    exit 0
}

function Find-Pythonw {
    foreach ($cmd in @(@('py', '-3'), @('python'))) {
        $exe = $cmd[0]
        if (-not (Get-Command $exe -ErrorAction SilentlyContinue)) { continue }
        $rest = @($cmd | Select-Object -Skip 1)
        try {
            $out = & $exe @rest -c "import sys; print(sys.executable); print(int(sys.version_info >= (3, 9)))" 2>$null
        } catch { continue }
        if ($LASTEXITCODE -ne 0 -or $out.Count -lt 2) { continue }
        if ($out[1].Trim() -ne '1') { continue }
        $w = Join-Path (Split-Path -Parent $out[0].Trim()) 'pythonw.exe'
        if (Test-Path -LiteralPath $w) { return $w }
    }
    return ''
}

if (-not $Pythonw) { $Pythonw = Find-Pythonw }
if (-not $Pythonw -or -not (Test-Path -LiteralPath $Pythonw)) {
    throw 'pythonw.exe of Python 3.9 or later not found (install Python from python.org, or give -Pythonw <path>)'
}
foreach ($f in @($Starter, $Icon)) {
    if (-not (Test-Path -LiteralPath $f)) { throw "Missing $f" }
}
New-Item -ItemType Directory -Force -Path $ShortcutDir | Out-Null

$sh = New-Object -ComObject WScript.Shell
$s = $sh.CreateShortcut($Lnk)
$s.TargetPath = $Pythonw
$s.Arguments = '"' + $Starter + '"'
$s.WorkingDirectory = $Repo
$s.IconLocation = "$Icon,0"
$s.Description = 'AZOS: triplex helicopter fly-by-wire simulator (starts it, or shows its launcher)'
$s.Save()
[AzosShortcut.Lnk]::SetAumid($Lnk, $Aumid)

Show-Shortcut $Lnk
''
'Installed. Pin it to the taskbar: Start > All > AZOS > right-click > Pin to taskbar.'
'Then click it: the simulator starts hidden and the AZOS launcher opens.'
