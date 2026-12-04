# AZOS image generator (Unreal Engine 5.8): one-time setup.
#   1. finds Unreal Engine 5.8 (Epic launcher record, registry or -EngineDir)
#   2. keeps the large folders (Binaries, Intermediate, Saved, DerivedDataCache, the Cesium plugin)
#      in <WorkDir>\project and links them into the project (directory junctions)
#   3. installs Cesium for Unreal v2.31.0 for the project (unless the engine already has it)
#   4. compiles the AzosIG editor module
#   5. generates the materials (Scripts/generate_assets.py)
# Needs no administrator rights and installs nothing system-wide.
# Usage:  powershell -ExecutionPolicy Bypass -File ig\unreal\setup.ps1 [-EngineDir <dir>] [-WorkDir D:\AzosIG] [-CacheDir <dir>] [-NoJunctions] [-Jobs <n>]
#   -Jobs <n>: at most n compilers at once, without the build accelerator (for a computer short of
#   memory: the accelerator keeps its outputs in memory and the paging file grows on C:)
#   -CacheDir <dir>: where the engine's DDC and Zen caches go (default: WorkDir). A second checkout
#   (a development worktree with -WorkDir D:\AzosIG\dev) shares the first one's caches with
#   -CacheDir D:\AzosIG: one Zen server for both, and the shaders are compiled once.
param(
    [string]$EngineDir = "",
    [string]$WorkDir = "D:\AzosIG",
    [string]$CacheDir = "",
    [switch]$SkipBuild,
    [switch]$NoJunctions,
    [switch]$SkipAssets,
    [int]$Jobs = 0
)
$ErrorActionPreference = "Stop"
if ($CacheDir -eq "") { $CacheDir = $WorkDir }

$EngineVersion = "5.8"
$CesiumVersion = "v2.31.0"
$CesiumAsset = "CesiumForUnreal-58-$CesiumVersion.zip"
$CesiumUrl = "https://github.com/CesiumGS/cesium-unreal/releases/download/$CesiumVersion/$CesiumAsset"
$CesiumMinBytes = 100MB

$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$ProjectDir = Join-Path $Here "AzosIG"
$Project = Join-Path $ProjectDir "AzosIG.uproject"
$RepoRoot = (Resolve-Path (Join-Path $Here "..\..")).Path

# The engine's derived-data and shader caches (tens of GB) go to the work drive, not to
# %LOCALAPPDATA% (for this script's processes only; run_ig.bat and build.ps1 do the same).
$DdcDir = Join-Path $CacheDir "DDC"
$ZenDir = Join-Path $CacheDir "Zen"
New-Item -ItemType Directory -Force $DdcDir, $ZenDir | Out-Null
Set-Item -Path "Env:UE-LocalDataCachePath" -Value $DdcDir
Set-Item -Path "Env:UE-ZenDataPath" -Value $ZenDir

function Find-Engine {
    if ($EngineDir -ne "") { return $EngineDir }
    if ($env:AZOS_UE_DIR) { return $env:AZOS_UE_DIR }
    $dat = "C:\ProgramData\Epic\UnrealEngineLauncher\LauncherInstalled.dat"
    if (Test-Path $dat) {
        $list = (Get-Content $dat -Raw | ConvertFrom-Json).InstallationList
        foreach ($item in $list) {
            if ($item.AppName -eq "UE_$EngineVersion") { return $item.InstallLocation }
        }
    }
    foreach ($key in @("HKLM:\SOFTWARE\EpicGames\Unreal Engine\$EngineVersion", "HKLM:\SOFTWARE\WOW6432Node\EpicGames\Unreal Engine\$EngineVersion")) {
        if (Test-Path $key) {
            $dir = (Get-ItemProperty $key).InstalledDirectory
            if ($dir) { return $dir }
        }
    }
    foreach ($dir in @("D:\Epic Games\UE_$EngineVersion", "C:\Program Files\Epic Games\UE_$EngineVersion")) {
        if (Test-Path $dir) { return $dir }
    }
    return ""
}

$Engine = Find-Engine
$Editor = Join-Path $Engine "Engine\Binaries\Win64\UnrealEditor.exe"
$EditorCmd = Join-Path $Engine "Engine\Binaries\Win64\UnrealEditor-Cmd.exe"
$BuildBat = Join-Path $Engine "Engine\Build\BatchFiles\Build.bat"
if ($Engine -eq "" -or -not (Test-Path $Editor)) {
    Write-Host "Unreal Engine $EngineVersion not found. Install it with the Epic Games Launcher (Unreal Engine > Library > +)," -ForegroundColor Red
    Write-Host "or pass -EngineDir <folder that contains Engine\Binaries\Win64\UnrealEditor.exe>." -ForegroundColor Red
    exit 1
}
Write-Host "Unreal Engine $EngineVersion : $Engine"

# --- Large folders on the work drive ---------------------------------------------------------
# A directory junction needs no administrator rights; git ignores these folders.
function Link-ToWorkDir([string]$Rel) {
    $src = Join-Path $ProjectDir $Rel
    $dst = Join-Path $WorkDir ("project\" + $Rel)
    New-Item -ItemType Directory -Force $dst | Out-Null
    $item = Get-Item $src -Force -ErrorAction SilentlyContinue
    if ($item -and ($item.Attributes -band [IO.FileAttributes]::ReparsePoint)) { return }
    if ($item) {
        robocopy $src $dst /E /MOVE /R:1 /W:1 /NFL /NDL /NJH /NJS /NP | Out-Null
        if (Test-Path $src) { Remove-Item -Recurse -Force $src }
    }
    New-Item -ItemType Directory -Force (Split-Path $src) | Out-Null
    cmd /c mklink /J "$src" "$dst" | Out-Null
    Write-Host "$Rel -> $dst"
}
if (-not $NoJunctions) {
    foreach ($rel in @("Binaries", "Intermediate", "Saved", "DerivedDataCache")) { Link-ToWorkDir $rel }
}

# --- Cesium for Unreal -----------------------------------------------------------------------
$ProjectPlugin = Join-Path $ProjectDir "Plugins\CesiumForUnreal\CesiumForUnreal.uplugin"
$PluginStore = Join-Path $WorkDir "project\Plugins\CesiumForUnreal"
if ($NoJunctions) { $PluginStore = Join-Path $ProjectDir "Plugins\CesiumForUnreal" }
$EnginePlugin = Get-ChildItem -Path (Join-Path $Engine "Engine\Plugins") -Filter "CesiumForUnreal.uplugin" -Recurse -ErrorAction SilentlyContinue | Select-Object -First 1
if (Test-Path $ProjectPlugin) {
    Write-Host "Cesium for Unreal: in the project ($ProjectPlugin)"
} elseif ($EnginePlugin) {
    Write-Host "Cesium for Unreal: installed in the engine ($($EnginePlugin.FullName))"
} else {
    $Downloads = Join-Path $WorkDir "downloads"
    New-Item -ItemType Directory -Force $Downloads | Out-Null
    $Zip = Join-Path $Downloads $CesiumAsset
    if (-not (Test-Path $Zip) -or (Get-Item $Zip).Length -lt $CesiumMinBytes) {
        Write-Host "Downloading $CesiumUrl (about 1.3 GB) ..."
        $ProgressPreference = "SilentlyContinue"
        Invoke-WebRequest -Uri $CesiumUrl -OutFile $Zip -UseBasicParsing
    }
    if ((Get-Item $Zip).Length -lt $CesiumMinBytes) {
        Write-Host "The Cesium download is too small ($((Get-Item $Zip).Length) bytes): delete $Zip and run again." -ForegroundColor Red
        exit 1
    }
    $Unpack = Join-Path $Downloads "cesium-unpack"
    if (Test-Path $Unpack) { Remove-Item -Recurse -Force $Unpack }
    Write-Host "Unpacking (several minutes) ..."
    Expand-Archive -Path $Zip -DestinationPath $Unpack
    $Found = Get-ChildItem -Path $Unpack -Filter "CesiumForUnreal.uplugin" -Recurse | Select-Object -First 1
    if (-not $Found) {
        Write-Host "CesiumForUnreal.uplugin not found in $Zip" -ForegroundColor Red
        exit 1
    }
    if (Test-Path $PluginStore) { Remove-Item -Recurse -Force $PluginStore }
    New-Item -ItemType Directory -Force (Split-Path $PluginStore) | Out-Null
    robocopy $Found.Directory.FullName $PluginStore /E /MOVE /R:1 /W:1 /NFL /NDL /NJH /NJS /NP | Out-Null
    if ($LASTEXITCODE -ge 8) {
        Write-Host "Could not move the plugin to $PluginStore (robocopy exit $LASTEXITCODE)" -ForegroundColor Red
        exit 1
    }
    Remove-Item -Recurse -Force $Unpack -ErrorAction SilentlyContinue
    Write-Host "Cesium for Unreal $CesiumVersion unpacked to $PluginStore"
}
if (-not $NoJunctions -and -not $EnginePlugin) { Link-ToWorkDir "Plugins\CesiumForUnreal" }

# --- Compile ---------------------------------------------------------------------------------
if (-not $SkipBuild) {
    Write-Host "Compiling AzosIGEditor (first time: several minutes) ..."
    # -DisableAdaptiveUnity: the plugin's sources are outside git (junction), and adaptive unity
    # would compile each of its ~190 files on its own
    $Limit = @()
    if ($Jobs -gt 0) { $Limit = @("-NoUBA", "-MaxParallelActions=$Jobs") }
    & $BuildBat AzosIGEditor Win64 Development "-Project=$Project" -WaitMutex -NoHotReload -DisableAdaptiveUnity @Limit
    if ($LASTEXITCODE -ne 0) {
        Write-Host "Compilation failed (exit $LASTEXITCODE). Visual Studio 2022 (or its Build Tools) with 'Desktop development with C++', MSVC v143, a Windows 10/11 SDK and the '.NET Framework 4.8 SDK' component is needed ('Could not find NetFxSDK install dir' means the last one is missing)." -ForegroundColor Red
        exit $LASTEXITCODE
    }
}

# --- Materials -------------------------------------------------------------------------------
if (-not $SkipAssets) {
    $Script = Join-Path $Here "AzosIG\Scripts\generate_assets.py"
    $Log = Join-Path $WorkDir "generate_assets.log"
    New-Item -ItemType Directory -Force $WorkDir | Out-Null
    Write-Host "Generating materials (log: $Log) ..."
    & $EditorCmd $Project -run=pythonscript "-script=$Script" "-ZenDataPath=$ZenDir" "-LocalDataCachePath=$DdcDir" -unattended -nop4 -nosplash -NullRHI -stdout -FullStdOutLogOutput 2>&1 | Out-File -Encoding utf8 $Log
    $Summary = Select-String -Path $Log -Pattern "AZOS generate_assets" | ForEach-Object { $_.Line }
    if ($Summary) { $Summary | ForEach-Object { Write-Host $_ } } else { Write-Host "No result from the generator: see $Log" -ForegroundColor Yellow }
}

# --- Key -------------------------------------------------------------------------------------
$Config = Join-Path $RepoRoot "groundstation\local_config.json"
$HasKey = $false
if ($env:AZOS_GOOGLE_MAP_TILES_KEY) { $HasKey = $true }
elseif (Test-Path $Config) {
    try { $HasKey = [bool]((Get-Content $Config -Raw | ConvertFrom-Json).googleMapTilesKey) } catch { $HasKey = $false }
}
if ($HasKey) {
    Write-Host "Google Map Tiles key: found (not shown)."
} else {
    Write-Host "No Google Map Tiles key: the IG shows a flat ground. Put {""googleMapTilesKey"": ""...""} in groundstation\local_config.json (ignored by git)." -ForegroundColor Yellow
}
Write-Host "Done. Start the IG with ig\unreal\run_ig.bat, then the simulator with --ig 127.0.0.1:47100."
