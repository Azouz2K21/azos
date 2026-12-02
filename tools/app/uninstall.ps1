<#
.SYNOPSIS
  Removes the AZOS Start-menu entry made by tools\app\install.ps1.

.DESCRIPTION
  Deletes AZOS.lnk from the current user's Start menu Programs folder. A taskbar pin of it is
  removed by hand (right-click the AZOS taskbar button > Unpin from taskbar). The AZOS browser
  profile of the app windows (%LOCALAPPDATA%\AZOS\browser) is kept unless -RemoveProfile is given.

.PARAMETER ShortcutDir
  Folder of the shortcut (default: the current user's Start menu Programs folder).

.PARAMETER RemoveProfile
  Also delete the app windows' browser profile (%LOCALAPPDATA%\AZOS\browser).
#>
param(
    [string]$ShortcutDir = [Environment]::GetFolderPath('Programs'),
    [switch]$RemoveProfile
)
$ErrorActionPreference = 'Stop'

$Lnk = Join-Path $ShortcutDir 'AZOS.lnk'
if (Test-Path -LiteralPath $Lnk) {
    Remove-Item -LiteralPath $Lnk -Force
    "Removed $Lnk"
} else {
    "No $Lnk"
}
if ($RemoveProfile) {
    $dir = Join-Path $env:LOCALAPPDATA 'AZOS\browser'
    if (Test-Path -LiteralPath $dir) {
        Remove-Item -LiteralPath $dir -Recurse -Force
        "Removed $dir"
    }
}
'A taskbar pin is removed by hand: right-click the AZOS button > Unpin from taskbar.'
