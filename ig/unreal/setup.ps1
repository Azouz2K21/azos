# AZOS image generator (Unreal Engine 5.8): one-time setup.
#   1. finds Unreal Engine 5.8 (Epic launcher record, registry or -EngineDir)
#   2. installs Cesium for Unreal v2.31.0 into the project (unless the engine already has it)
#   3. compiles the AzosIG editor module
#   4. generates the materials (Scripts/generate_assets.py)
# Needs no administrator rights and installs nothing system-wide.
# Usage:  powershell -ExecutionPolicy Bypass -File ig\unreal\setup.ps1 [-EngineDir <dir>] [-WorkDir D:\AzosIG]
param(
    [string]$EngineDir = "",
    [string]$WorkDir = "D:\AzosIG",
    [switch]$SkipBuild,
    [switch]$SkipAssets
)
$ErrorActionPreference = "Stop"

$EngineVersion = "5.8"
$CesiumVersion = "v2.31.0"
$CesiumAsset = "CesiumForUnreal-58-$CesiumVersion.zip"
$CesiumUrl = "https://github.com/CesiumGS/cesium-unreal/releases/download/$CesiumVersion/$CesiumAsset"
$CesiumMinBytes = 100MB

$Here = Split-Path -Parent $MyInvocation.MyCommand.Path
$Project = Join-Path $Here "AzosIG\AzosIG.uproject"
$RepoRoot = (Resolve-Path (Join-Path $Here "..\..")).Path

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

# --- Cesium for Unreal -----------------------------------------------------------------------
$ProjectPlugin = Join-Path $Here "AzosIG\Plugins\CesiumForUnreal\CesiumForUnreal.uplugin"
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
    Write-Host "Unpacking ..."
    Expand-Archive -Path $Zip -DestinationPath $Unpack
    $Found = Get-ChildItem -Path $Unpack -Filter "CesiumForUnreal.uplugin" -Recurse | Select-Object -First 1
    if (-not $Found) {
        Write-Host "CesiumForUnreal.uplugin not found in $Zip" -ForegroundColor Red
        exit 1
    }
    $Plugins = Join-Path $Here "AzosIG\Plugins"
    New-Item -ItemType Directory -Force $Plugins | Out-Null
    Move-Item -Path $Found.Directory.FullName -Destination (Join-Path $Plugins "CesiumForUnreal")
    Remove-Item -Recurse -Force $Unpack
    Write-Host "Cesium for Unreal $CesiumVersion installed in the project (Plugins\CesiumForUnreal, ignored by git)"
}

# --- Compile ---------------------------------------------------------------------------------
if (-not $SkipBuild) {
    Write-Host "Compiling AzosIGEditor (first time: several minutes) ..."
    & $BuildBat AzosIGEditor Win64 Development "-Project=$Project" -WaitMutex -NoHotReload
    if ($LASTEXITCODE -ne 0) {
        Write-Host "Compilation failed (exit $LASTEXITCODE). Visual Studio 2022 (or its Build Tools) with 'Desktop development with C++', MSVC v143 and a Windows 10/11 SDK is needed." -ForegroundColor Red
        exit $LASTEXITCODE
    }
}

# --- Materials -------------------------------------------------------------------------------
if (-not $SkipAssets) {
    $Script = Join-Path $Here "AzosIG\Scripts\generate_assets.py"
    $Log = Join-Path $WorkDir "generate_assets.log"
    New-Item -ItemType Directory -Force $WorkDir | Out-Null
    Write-Host "Generating materials (log: $Log) ..."
    & $EditorCmd $Project -run=pythonscript "-script=$Script" -unattended -nop4 -nosplash -NullRHI -stdout -FullStdOutLogOutput 2>&1 | Out-File -Encoding utf8 $Log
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
