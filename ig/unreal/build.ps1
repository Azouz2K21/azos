# AZOS image generator: package a standalone Windows build (no editor needed to run it).
# Usage:  powershell -ExecutionPolicy Bypass -File ig\unreal\build.ps1 [-EngineDir <dir>] [-Out D:\AzosIG\package]
#             [-MaxParallelActions <n>]   (compilers at once; 0: as many as the engine likes)
# Run setup.ps1 first (Cesium plugin and materials). Output: <Out>\Windows\AzosIG.exe
param(
    [string]$EngineDir = "",
    [string]$Out = "D:\AzosIG\package",
    [ValidateSet("Development", "Shipping")]
    [string]$Configuration = "Development",
    [int]$MaxParallelActions = 0
)
$ErrorActionPreference = "Stop"
$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$Project = Join-Path $Here "AzosIG\AzosIG.uproject"

if ($EngineDir -eq "") {
    if ($env:AZOS_UE_DIR) { $EngineDir = $env:AZOS_UE_DIR }
    else {
        $dat = "C:\ProgramData\Epic\UnrealEngineLauncher\LauncherInstalled.dat"
        if (Test-Path $dat) {
            foreach ($item in (Get-Content $dat -Raw | ConvertFrom-Json).InstallationList) {
                if ($item.AppName -eq "UE_5.8") { $EngineDir = $item.InstallLocation }
            }
        }
        if ($EngineDir -eq "" -and (Test-Path "D:\Epic Games\UE_5.8")) { $EngineDir = "D:\Epic Games\UE_5.8" }
    }
}
$Uat = Join-Path $EngineDir "Engine\Build\BatchFiles\RunUAT.bat"
if (-not (Test-Path $Uat)) {
    Write-Host "RunUAT.bat not found under '$EngineDir': pass -EngineDir <Unreal Engine 5.8 folder>." -ForegroundColor Red
    exit 1
}
New-Item -ItemType Directory -Force $Out | Out-Null
# Engine caches on the work drive (see setup.ps1)
$WorkDir = Split-Path -Parent $Out
$DdcDir = Join-Path $WorkDir "DDC"
$ZenDir = Join-Path $WorkDir "Zen"
New-Item -ItemType Directory -Force $DdcDir, $ZenDir | Out-Null
Set-Item -Path "Env:UE-LocalDataCachePath" -Value $DdcDir
Set-Item -Path "Env:UE-ZenDataPath" -Value $ZenDir
$UbtArgs = "-DisableAdaptiveUnity"
if ($MaxParallelActions -gt 0) { $UbtArgs += " -MaxParallelActions=$MaxParallelActions" }
& $Uat BuildCookRun "-project=$Project" -noP4 -platform=Win64 "-clientconfig=$Configuration" -build -cook -stage -pak -iostore -prereqs -archive "-archivedirectory=$Out" -utf8output "-ubtargs=$UbtArgs"
if ($LASTEXITCODE -ne 0) {
    Write-Host "Packaging failed (exit $LASTEXITCODE): see the log above." -ForegroundColor Red
    exit $LASTEXITCODE
}
# The helicopter model, read at run time from <package>\AzosIG\Models (tools/export_heli_glb.py writes it)
$Model = Join-Path $Here "..\..\assets\models\azos_heli.glb"
if (Test-Path $Model) {
    $Models = Join-Path $Out "Windows\AzosIG\Models"
    New-Item -ItemType Directory -Force $Models | Out-Null
    Copy-Item -Force $Model $Models
} else {
    Write-Host "No assets\models\azos_heli.glb (python tools/export_heli_glb.py): the IG draws its placeholder helicopter." -ForegroundColor Yellow
}
Write-Host "Packaged: $Out\Windows\AzosIG.exe (start it with ig\unreal\run_ig.bat)"
