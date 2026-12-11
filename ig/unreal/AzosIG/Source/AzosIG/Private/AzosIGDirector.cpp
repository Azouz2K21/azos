// The image generator's main loop. See AzosIGDirector.h and docs/icd/cigi-ig.md.
#include "AzosIGDirector.h"
#include "AzosObstacles.h"

#include "AzosAssets.h"
#include "AzosAuralPlayer.h"
#include "AzosCameraPawn.h"
#include "AzosEnvironment.h"
#include "AzosHelicopter.h"
#include "AzosIG.h"
#include "AzosLogRedaction.h"
#include "AzosTileExcluder.h"
#include "Cesium3DTileset.h"
#include "Cesium3DTilesetLoadFailureDetails.h"
#include "CesiumGeoreference.h"
#include "CesiumGlobeAnchorComponent.h"
#include "CesiumIonRasterOverlay.h"
#include "CesiumRasterOverlay.h"
#include "CesiumRasterOverlayLoadFailureDetails.h"
#include "CesiumRuntime.h"
#include "CesiumSampleHeightResult.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/HitResult.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"
#include "Framework/Application/SlateApplication.h"
#include "GameFramework/PlayerController.h"
#include "GenericPlatform/GenericApplication.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformMisc.h"
#include "HAL/PlatformTime.h"
#include "Misc/CommandLine.h"
#include "Misc/ConfigCacheIni.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "UnrealClient.h"
#include "UnrealEngine.h"
#include "Widgets/SWindow.h"

#include <CesiumAsync/ICacheDatabase.h>
#include <limits>

#if PLATFORM_WINDOWS
#include "Windows/WindowsHWrapper.h"
#endif

// windows.h (pulled in by a dependency) maps GetEnvironmentVariable to GetEnvironmentVariableW
#ifdef GetEnvironmentVariable
#undef GetEnvironmentVariable
#endif

namespace
{
	using namespace AzosIG;

	const TCHAR* const SettingsSection = TEXT("AzosIG");
	const TCHAR* const KeyEnvironmentVariable = TEXT("AZOS_GOOGLE_MAP_TILES_KEY");
	const TCHAR* const KeyField = TEXT("googleMapTilesKey");
	const TCHAR* const MonthlyCapField = TEXT("googleTilesMonthlyCap");
	const TCHAR* const DailyCapField = TEXT("googleTilesDailyCap");
	// Overrides of the caps (tests): command line first, then environment, then local_config.json
	const TCHAR* const MonthlyCapOption = TEXT("GoogleTilesMonthlyCap=");
	const TCHAR* const DailyCapOption = TEXT("GoogleTilesDailyCap=");
	const TCHAR* const MonthlyCapEnvironmentVariable = TEXT("AZOS_GOOGLE_TILES_MONTHLY_CAP");
	const TCHAR* const DailyCapEnvironmentVariable = TEXT("AZOS_GOOGLE_TILES_DAILY_CAP");
	const TCHAR* const KeyHeader = TEXT("X-Goog-Api-Key");
	const TCHAR* const IonTokenEnvironmentVariable = TEXT("AZOS_CESIUM_ION_TOKEN");
	const TCHAR* const IonTokenField = TEXT("cesiumIonToken");
	constexpr int32 IonTokenMinChars = 20;
	constexpr int32 IonTokenMaxChars = 4096;      // a JWT
	const TCHAR* const WorldField = TEXT("igWorld");
	const TCHAR* const WorldOption = TEXT("AzosWorld=");
	const TCHAR* const WorldCesium = TEXT("cesium");
	const TCHAR* const WorldGoogle = TEXT("google");
	const TCHAR* const WorldFlat = TEXT("flat");
	// Cesium ion assets in every account's asset depot (free on the Community plan)
	constexpr int64 IonWorldTerrainAsset = 1;
	constexpr int64 IonBingAerialAsset = 2;
	constexpr int64 IonSentinel2Asset = 3954;
	constexpr int64 IonOsmBuildingsAsset = 96188;
	const TCHAR* const DefaultTilesetUrl = TEXT("https://tile.googleapis.com/v1/3dtiles/root.json");
	// The Google world's low-tile profile (Google bills every tile): docs/design/google-tiles-budget.md
	constexpr double GoogleScreenSpaceError = 32.0;
	constexpr double GoogleMaxLoadKm = 4.0;
	constexpr int32 GoogleSimultaneousLoads = 8;
	// Without preloading, refine past tiles still loading instead of loading the parent ("kicking"
	// the descendants): only the tiles drawn in the end are requested.
	constexpr int32 NoKickDescendantLimit = 1000000;
	constexpr double MinScreenSpaceError = 1.0;
	constexpr double MaxScreenSpaceError = 256.0;
	constexpr double MinImageryScreenSpaceError = 0.5;
	constexpr int32 MinImageryTexture = 256;
	constexpr int32 MaxImageryTexture = 8192;
	constexpr int32 MaxSimultaneousLoads = 64;
	constexpr int32 KeyMinChars = 20;
	constexpr int32 KeyMaxChars = 128;
	constexpr double DatumRetryS = 5.0;
	constexpr double FlatGroundSizeM = 40000.0;   // flat ground without tiles: 40 km square under the ownship
	constexpr double EnginePlaneSizeM = 1.0;      // /Engine/BasicShapes/Plane is 1 m square
	constexpr double ObstacleSetTimeoutS = 2.0;   // the obstacle set component missing this long: no obstacles
	constexpr double ObstacleGroundEveryS = 5.0;  // the terrain under a grounded obstacle traced again (finer tiles)
	constexpr double ObstacleGroundRetryS = 0.5;  // and while it has not loaded
	constexpr double ObstacleMaxBelowM = 300.0;   // never drawn further down than this below its bottom
	constexpr double HostSilentS = 1.0;
	// the pilot guidance's overlay page (docs/icd/ground-station-protocol.md "Overlay page")
	const TCHAR* const GuidePageName = TEXT("overlay");
	const TCHAR* const GuideTitle = TEXT("AZOS overlay");
	constexpr int32 GuideMaxHeightPx = 1080; // drawn at the window's size up to this height, then scaled
	constexpr int32 GuideRateHz = 15;
	constexpr float FrameRateSmoothing = 0.05f;
	constexpr float MouseLookDegPerCount = 0.15f;
	// The cockpit view's resting look and its glance at the panel come from the host (View Control
	// angles, View component Glance: sim/ig_params.h IG_VIEW_*, IG_GLANCE_*, the ground station's
	// CAMERA.COCKPIT; tools/check_rules.py --check keeps them equal)
	constexpr float SmallestGlanceTimeS = 0.001f;
	constexpr float OrbitDegPerCount = 0.3f;
	constexpr double OrbitAutoDegS = 6.0;
	constexpr double OrbitIdleS = 3.0;
	constexpr double ChaseLagS = 0.6;
	constexpr double ChaseHeightRatio = 0.28;
	constexpr double TowerSpanM = 25.0;           // the tower view keeps about 25 m in the picture
	constexpr float DefaultFovDeg = 70.0f;
	constexpr double FreeFastFactor = 6.0;
	constexpr double FirstShotS = 20.0;           // let the tiles stream before the first picture
	constexpr double ShotPollS = 0.25;            // -AzosShotEvery=0: look for a request this often
	const TCHAR* const ShotRequestFile = TEXT("request.txt");
	constexpr double ShotSettleMinS = 2.5;        // a requested picture waits at least this long (new tiles queue)
	constexpr double ShotSettleMaxS = 120.0;      // and at most this long for the tiles to load
	constexpr double StatsEveryS = 10.0;          // frame-rate line in the log
	constexpr double DisplayHostTimeoutS = 2.0;   // no host frames this long: the cockpit displays go dark
	constexpr double DisplayNearM = 8.0;          // camera nearer the ownship than this: displays redrawn
	constexpr int32 MinDisplayPixels = 64;
	constexpr int32 MaxDisplayPixels = 4096;
	constexpr double ShotSwitchS = 1.0;           // next view this long after a picture is requested
	constexpr double ShotMinEveryS = 2.0;
	// Ground: HOT line traces from above the highest terrain to below the lowest
	constexpr double TraceTopM = 9000.0;
	constexpr double TraceBottomM = -500.0;
	// After the ownship jumps this far between two requests (a start somewhere else) its terrain is
	// first the coarse tiles: the answers wait until the view's tiles are loaded (at least
	// HotHoldMinS, at most HotHoldMaxS), so that the host takes the detailed ground at once
	constexpr double HotJumpM = 1000.0;
	constexpr double HotHoldMinS = 1.0;
	constexpr double HotHoldMaxS = 25.0;
	constexpr double HotHoldFrameS = 0.1; // the most one frame counts towards it (an IG that starts stalls for a minute)
	constexpr double MetresPerDegree = 111195.0;  // of latitude, on the mean Earth sphere
	// Cameras: a sphere this big stays clear of terrain and buildings, at least this high above them
	constexpr double CameraRadiusM = 0.5;
	constexpr double CameraClearM = 1.5;
	constexpr double CameraProbeM = 300.0;        // the ground under a camera is looked for this far up and down
	// The ownship is raised when the host's height would put its skids into the drawn ground: by as
	// much as it takes with a simulator that flies on this picture's ground (nothing that is drawn can
	// be entered: against a steep wall at 4 x speed the simulator's position is tens of metres inside
	// it for the few frames until it ends the flight), by at most this much with an older one
	constexpr double OwnRaiseMaxM = 5.0;
	// The controller's look (View component Look)
	constexpr float ChaseLookBackS = 1.2f;        // the chase view swings back behind this fast when released
	constexpr float LookPitchMinDeg = -5.0f;
	constexpr float LookPitchMaxDeg = 85.0f;
	constexpr uint32 MenuMaxSteps = 8;            // presses taken from the host per frame and key
	constexpr double QuitDelayS = 0.5;            // the host gets the quit request before the IG goes
	constexpr float DefaultVolume = 0.8f;
	constexpr int32 RequestHoldFrames = 3;        // a request stays in this many messages before the next
	constexpr int32 RequestQueueMax = 8;
	const TCHAR* const MonitorOption = TEXT("AzosMonitor=");

	uint32 WordFromFloat(float F)
	{
		uint32 W;
		FMemory::Memcpy(&W, &F, sizeof(W));
		return W;
	}

	FVector LookRotation(const FVector& From, const FVector& To, const FVector& Up, FRotator& Out)
	{
		const FVector Dir = (To - From).GetSafeNormal();
		Out = FRotationMatrix::MakeFromXZ(Dir.IsNearlyZero() ? FVector::ForwardVector : Dir, Up).Rotator();
		return Dir;
	}

	double WrapDeg180(double A)
	{
		return FMath::Fmod(A + 540.0, 360.0) - 180.0;
	}

	/** A monitor, numbered as the AZOS app numbers them (sim/app_host.c): by the number of its
	    Windows device name (\\.\DISPLAY1, \\.\DISPLAY2, ...). */
	struct FAzosMonitorEntry
	{
		FPlatformRect Rect;
		bool bPrimary = false;
		int32 Device = 0;
	};

#if PLATFORM_WINDOWS
	BOOL CALLBACK AddAzosMonitor(HMONITOR Handle, HDC, LPRECT, LPARAM Param)
	{
		MONITORINFOEXW Info;
		FMemory::Memzero(Info);
		Info.cbSize = sizeof(Info);
		if (::GetMonitorInfoW(Handle, &Info))
		{
			FAzosMonitorEntry M;
			M.Rect = FPlatformRect(Info.rcMonitor.left, Info.rcMonitor.top, Info.rcMonitor.right, Info.rcMonitor.bottom);
			M.bPrimary = (Info.dwFlags & MONITORINFOF_PRIMARY) != 0;
			const FString Name(Info.szDevice);
			int32 I = Name.Len();
			while (I > 0 && FChar::IsDigit(Name[I - 1]))
			{
				--I;
			}
			M.Device = FCString::Atoi(*Name.Mid(I));
			reinterpret_cast<TArray<FAzosMonitorEntry>*>(Param)->Add(M);
		}
		return 1; // go on (TRUE: UE's Windows wrapper hides it)
	}
#endif

	/** The monitors in the AZOS app's order; elsewhere than Windows, as Slate lists them. */
	TArray<FAzosMonitorEntry> ListAzosMonitors()
	{
		TArray<FAzosMonitorEntry> List;
#if PLATFORM_WINDOWS
		::EnumDisplayMonitors(nullptr, nullptr, &AddAzosMonitor, reinterpret_cast<LPARAM>(&List));
#endif
		if (List.Num() == 0 && FSlateApplication::IsInitialized())
		{
			FDisplayMetrics Metrics;
			FSlateApplication::Get().GetCachedDisplayMetrics(Metrics);
			for (int32 I = 0; I < Metrics.MonitorInfo.Num(); ++I)
			{
				FAzosMonitorEntry M;
				M.Rect = Metrics.MonitorInfo[I].DisplayRect;
				M.bPrimary = Metrics.MonitorInfo[I].bIsPrimary;
				M.Device = I + 1;
				List.Add(M);
			}
		}
		List.StableSort([](const FAzosMonitorEntry& A, const FAzosMonitorEntry& B) { return A.Device < B.Device; });
		return List;
	}
}

AAzosIGDirector::AAzosIGDirector()
{
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.TickGroup = TG_PrePhysics;
	Root = CreateDefaultSubobject<USceneComponent>(TEXT("Director"));
	RootComponent = Root;
	GlobeAnchor = CreateDefaultSubobject<UCesiumGlobeAnchorComponent>(TEXT("GlobeAnchor"));
	FlatGround = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("FlatGround"));
	FlatGround->SetupAttachment(Root);
	FlatGround->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	FlatGround->SetUsingAbsoluteLocation(true);
	FlatGround->SetUsingAbsoluteRotation(true);
	FlatGround->SetVisibility(false);
}

void AAzosIGDirector::LoadSettings()
{
	TilesetUrl = DefaultTilesetUrl;
	GoogleLoading = { GoogleScreenSpaceError, false, GoogleMaxLoadKm, GoogleSimultaneousLoads };
	if (GConfig != nullptr)
	{
		GConfig->GetInt(SettingsSection, TEXT("CigiPort"), CigiPort, GGameIni);
		GConfig->GetString(SettingsSection, TEXT("TilesetUrl"), TilesetUrl, GGameIni);
		GConfig->GetDouble(SettingsSection, TEXT("MaximumScreenSpaceError"), ScreenSpaceError, GGameIni);
		GConfig->GetDouble(SettingsSection, TEXT("ImageryScreenSpaceError"), ImageryScreenSpaceError, GGameIni);
		GConfig->GetInt(SettingsSection, TEXT("ImageryTextureSize"), ImageryTextureSize, GGameIni);
		GConfig->GetDouble(SettingsSection, TEXT("GoogleScreenSpaceError"), GoogleLoading.ScreenSpaceError, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("GooglePreload"), GoogleLoading.bPreload, GGameIni);
		GConfig->GetDouble(SettingsSection, TEXT("GoogleMaxLoadKm"), GoogleLoading.MaxLoadKm, GGameIni);
		GConfig->GetInt(SettingsSection, TEXT("GoogleSimultaneousLoads"), GoogleLoading.SimultaneousLoads, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("FrozenView"), bFrozenView, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("GoogleKeyInUrl"), bKeyInUrl, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("ProceduralAudio"), bAudio, GGameIni);
		GConfig->GetFloat(SettingsSection, TEXT("Volume"), Volume, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("BuildingCollision"), bBuildingCollision, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("SceneryCollision"), bSceneryCollision, GGameIni);
		GConfig->GetInt(SettingsSection, TEXT("CollisionViewPixels"), CollisionViewPixels, GGameIni);
		GConfig->GetInt(SettingsSection, TEXT("Monitor"), Monitor, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("Displays"), DisplaySettings.bEnabled, GGameIni);
		GConfig->GetString(SettingsSection, TEXT("DisplayUrl"), DisplaySettings.UrlPattern, GGameIni);
		GConfig->GetInt(SettingsSection, TEXT("DisplayPort"), DisplaySettings.Port, GGameIni);
		GConfig->GetInt(SettingsSection, TEXT("DisplayWidth"), DisplaySettings.Width, GGameIni);
		GConfig->GetInt(SettingsSection, TEXT("DisplayHeight"), DisplaySettings.Height, GGameIni);
		GConfig->GetInt(SettingsSection, TEXT("DisplayRateHz"), DisplaySettings.RateHz, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("Overlay"), bGuideWanted, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("ShowRoute"), bShowRoute, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("VisionCamera"), bVisionCamera, GGameIni);
		GConfig->GetString(SettingsSection, TEXT("OverlayUrl"), GuideUrl, GGameIni);
		GConfig->GetFloat(SettingsSection, TEXT("DisplayBrightness"), DisplaySettings.Brightness, GGameIni);
	}
	// Command line overrides (tests and captures)
	const TCHAR* Line = FCommandLine::Get();
	FParse::Value(Line, TEXT("AzosSSE="), ScreenSpaceError);
	FParse::Value(Line, TEXT("AzosImagerySSE="), ImageryScreenSpaceError);
	FParse::Value(Line, TEXT("AzosImageryTextureSize="), ImageryTextureSize);
	FParse::Value(Line, TEXT("GoogleSSE="), GoogleLoading.ScreenSpaceError);
	FParse::Value(Line, TEXT("GoogleMaxLoadKm="), GoogleLoading.MaxLoadKm);
	FParse::Value(Line, TEXT("GoogleSimultaneousLoads="), GoogleLoading.SimultaneousLoads);
	FParse::Bool(Line, TEXT("GooglePreload="), GoogleLoading.bPreload);
	bFrozenView = bFrozenView || FParse::Param(Line, TEXT("AzosFrozenView"));
	bLowTileEverywhere = FParse::Param(Line, TEXT("AzosLowTileProfile"));
	ScreenSpaceError = FMath::Clamp(ScreenSpaceError, MinScreenSpaceError, MaxScreenSpaceError);
	GoogleLoading.ScreenSpaceError = FMath::Clamp(GoogleLoading.ScreenSpaceError, MinScreenSpaceError, MaxScreenSpaceError);
	GoogleLoading.MaxLoadKm = FMath::Max(GoogleLoading.MaxLoadKm, 0.0);
	GoogleLoading.SimultaneousLoads = FMath::Clamp(GoogleLoading.SimultaneousLoads, 1, MaxSimultaneousLoads);
	ImageryScreenSpaceError = FMath::Clamp(ImageryScreenSpaceError, MinImageryScreenSpaceError, MaxScreenSpaceError);
	ImageryTextureSize = static_cast<int32>(FMath::RoundUpToPowerOfTwo(static_cast<uint32>(FMath::Clamp(ImageryTextureSize, MinImageryTexture, MaxImageryTexture))));
	UE_LOG(LogAzosIG, Display,
		TEXT("Tile loading: Cesium world SSE %.1f, imagery SSE %.1f, %d px; Google SSE %.1f, preload %s, max load %s, %d loads at once%s%s"),
		ScreenSpaceError, ImageryScreenSpaceError, ImageryTextureSize, GoogleLoading.ScreenSpaceError, GoogleLoading.bPreload ? TEXT("on") : TEXT("off"),
		GoogleLoading.MaxLoadKm > 0.0 ? *FString::Printf(TEXT("%.1f km"), GoogleLoading.MaxLoadKm) : TEXT("none"), GoogleLoading.SimultaneousLoads,
		bLowTileEverywhere ? TEXT("; low-tile profile on every world") : TEXT(""), bFrozenView ? TEXT("; frozen view") : TEXT(""));
	TilesetUrl.TrimStartAndEndInline();
	if (!TilesetUrl.StartsWith(TEXT("https://")) || TilesetUrl.Len() <= 8)
	{
		// e.g. an unquoted value cut at "//", which the engine's config reader takes for a comment
		UE_LOG(LogAzosIG, Warning, TEXT("TilesetUrl \"%s\" is not an https:// address: using %s"), *TilesetUrl, DefaultTilesetUrl);
		TilesetUrl = DefaultTilesetUrl;
	}
	FParse::Value(FCommandLine::Get(), TEXT("CigiPort="), CigiPort);
	// -nosound (the AZOS app's sound setting off) turns the engine's audio off: the ground station
	// then says the aural alerts
	if (FParse::Param(FCommandLine::Get(), TEXT("NoAudio")) || FParse::Param(FCommandLine::Get(), TEXT("nosound")))
	{
		bAudio = false;
	}
	FParse::Value(Line, TEXT("AzosVolume="), Volume);
	Volume = FMath::IsFinite(Volume) ? FMath::Clamp(Volume, 0.0f, 1.0f) : DefaultVolume;
	FParse::Value(Line, MonitorOption, Monitor);
	Monitor = FMath::Max(Monitor, 0);
	FParse::Bool(Line, TEXT("AzosSolid="), bSceneryCollision);
	FParse::Value(Line, TEXT("AzosCollisionViewPixels="), CollisionViewPixels);
	CollisionViewPixels = FMath::Clamp(CollisionViewPixels, 0, 2048);
	bSceneryCollision = bSceneryCollision && bBuildingCollision; // the buildings need their physics meshes
	FParse::Bool(Line, TEXT("AzosDisplays="), DisplaySettings.bEnabled);
	FParse::Bool(Line, TEXT("AzosOverlay="), bGuideWanted);
	FParse::Bool(Line, TEXT("AzosShowRoute="), bShowRoute);
	FParse::Bool(Line, TEXT("AzosVisionCamera="), bVisionCamera);
	FParse::Value(Line, TEXT("AzosOverlayUrl="), GuideUrl, false);
	FParse::Value(Line, TEXT("AzosDisplayUrl="), DisplaySettings.UrlPattern, false);
	FParse::Value(Line, TEXT("AzosDisplayPort="), DisplaySettings.Port);
	FParse::Value(Line, TEXT("AzosDisplayRateHz="), DisplaySettings.RateHz);
	FParse::Value(Line, TEXT("AzosDisplayBrightness="), DisplaySettings.Brightness);
	if (DisplaySettings.Width > 0 && DisplaySettings.Height > 0)
	{
		DisplaySettings.Width = FMath::Clamp(DisplaySettings.Width, MinDisplayPixels, MaxDisplayPixels);
		DisplaySettings.Height = FMath::Clamp(DisplaySettings.Height, MinDisplayPixels, MaxDisplayPixels);
	}
	DisplaySettings.UrlPattern.TrimStartAndEndInline();
	FParse::Value(FCommandLine::Get(), TEXT("AzosShotDir="), ShotDir);
	FParse::Value(FCommandLine::Get(), TEXT("AzosShotEvery="), ShotEveryS);
	NextShot = FPlatformTime::Seconds() + FirstShotS;
}

TArray<FString> AAzosIGDirector::ConfigFiles() const
{
	TArray<FString> Files;
	FString Given;
	if (FParse::Value(FCommandLine::Get(), TEXT("AzosConfig="), Given))
	{
		Files.Add(Given);
	}
	Files.Add(FPaths::ConvertRelativePathToFull(FPaths::Combine(FPaths::ProjectDir(), TEXT("../../../groundstation/local_config.json"))));
	return Files;
}

namespace
{
	/** A cap: a whole number >= 0. */
	bool ParseCap(double Value, int32& Out)
	{
		if (Value < 0.0 || Value > static_cast<double>(TNumericLimits<int32>::Max()) || Value != FMath::FloorToDouble(Value))
		{
			return false;
		}
		Out = static_cast<int32>(Value);
		return true;
	}

	bool ParseCapText(const FString& Text, int32& Out)
	{
		const FString Trimmed = Text.TrimStartAndEnd();
		return !Trimmed.IsEmpty() && Trimmed.IsNumeric() && ParseCap(FCString::Atod(*Trimmed), Out);
	}
}

int32 AAzosIGDirector::ReadCap(const TCHAR* Field, const TCHAR* Option, const TCHAR* EnvironmentVariable, int32 Default, FString& Source) const
{
	int32 Cap = Default;
	FString Text;
	if (FParse::Value(FCommandLine::Get(), Option, Text))
	{
		if (ParseCapText(Text, Cap))
		{
			Source = TEXT("command line");
			return Cap;
		}
		UE_LOG(LogAzosIG, Warning, TEXT("-%s%s: must be a whole number >= 0 (ignored)"), Option, *Text);
	}
	Text = FPlatformMisc::GetEnvironmentVariable(EnvironmentVariable);
	if (!Text.IsEmpty())
	{
		if (ParseCapText(Text, Cap))
		{
			Source = EnvironmentVariable;
			return Cap;
		}
		UE_LOG(LogAzosIG, Warning, TEXT("%s=%s: must be a whole number >= 0 (ignored)"), EnvironmentVariable, *Text);
	}
	Source = TEXT("default");
	for (const FString& File : ConfigFiles())
	{
		FString Json;
		if (!FFileHelper::LoadFileToString(Json, *File))
		{
			continue;
		}
		TSharedPtr<FJsonObject> Object;
		const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Json);
		if (!FJsonSerializer::Deserialize(Reader, Object) || !Object.IsValid())
		{
			continue;
		}
		if (!Object->HasField(Field))
		{
			return Default;
		}
		double Value = 0.0;
		if (!Object->TryGetNumberField(Field, Value) || !ParseCap(Value, Cap))
		{
			UE_LOG(LogAzosIG, Warning, TEXT("%s: \"%s\" must be a whole number >= 0; using the default"), *FPaths::GetCleanFilename(File), Field);
			return Default;
		}
		Source = FPaths::GetCleanFilename(File);
		return Cap;
	}
	return Default;
}

bool AAzosIGDirector::ReadSecret(const TCHAR* EnvironmentVariable, const TCHAR* Field, int32 MinChars, int32 MaxChars, const TCHAR* AllowedChars,
	const TCHAR* What, FString& Out, FString& Source) const
{
	auto Valid = [&](const FString& K)
	{
		if (K.Len() < MinChars || K.Len() > MaxChars)
		{
			return false;
		}
		for (const TCHAR C : K)
		{
			if (!FChar::IsAlnum(C) && FCString::Strchr(AllowedChars, C) == nullptr)
			{
				return false;
			}
		}
		return true;
	};
	const FString FromEnv = FPlatformMisc::GetEnvironmentVariable(EnvironmentVariable);
	if (!FromEnv.IsEmpty())
	{
		if (Valid(FromEnv))
		{
			Out = FromEnv;
			AzosLogRedaction::Hide(Out); // before Cesium gets it
			Source = FString::Printf(TEXT("environment variable %s"), EnvironmentVariable);
			return true;
		}
		UE_LOG(LogAzosIG, Warning, TEXT("%s is set but does not look like %s (ignored)"), EnvironmentVariable, What);
	}
	for (const FString& File : ConfigFiles())
	{
		FString Text;
		if (!FFileHelper::LoadFileToString(Text, *File))
		{
			continue;
		}
		TSharedPtr<FJsonObject> Json;
		const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Text);
		FString FromFile;
		if (!FJsonSerializer::Deserialize(Reader, Json) || !Json.IsValid() || !Json->TryGetStringField(Field, FromFile))
		{
			UE_LOG(LogAzosIG, Display, TEXT("%s has no \"%s\" string (JSON)"), *FPaths::GetCleanFilename(File), Field);
			continue;
		}
		if (!Valid(FromFile.TrimStartAndEnd()))
		{
			UE_LOG(LogAzosIG, Warning, TEXT("%s: \"%s\" does not look like %s (ignored)"), *FPaths::GetCleanFilename(File), Field, What);
			continue;
		}
		Out = FromFile.TrimStartAndEnd();
		AzosLogRedaction::Hide(Out); // before Cesium gets it
		Source = FPaths::GetCleanFilename(File);
		return true;
	}
	Source = TEXT("none");
	return false;
}

bool AAzosIGDirector::ReadGoogleKey(FString& Key)
{
	return ReadSecret(KeyEnvironmentVariable, KeyField, KeyMinChars, KeyMaxChars, TEXT("-_"), TEXT("a Map Tiles API key"), Key, KeySource);
}

FString AAzosIGDirector::ReadConfigString(const TCHAR* Field) const
{
	for (const FString& File : ConfigFiles())
	{
		FString Text;
		if (!FFileHelper::LoadFileToString(Text, *File))
		{
			continue;
		}
		TSharedPtr<FJsonObject> Json;
		const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Text);
		FString Value;
		if (FJsonSerializer::Deserialize(Reader, Json) && Json.IsValid() && Json->TryGetStringField(Field, Value))
		{
			return Value;
		}
	}
	return FString();
}

void AAzosIGDirector::BeginPlay()
{
	Super::BeginPlay();
	LoadSettings();
	if (!FParse::Param(FCommandLine::Get(), TEXT("AzosDebugMessages")) && GEngine != nullptr)
	{
		// Only the IG's own HUD is drawn: no engine notices ("Preparing shaders", ...) on screen.
		GEngine->Exec(GetWorld(), TEXT("DisableAllScreenMessages"));
	}
	FAzosTileBudget::Hook(); // requests per picture and per run, any world
	// Cesium keeps HTTP answers on disk only as their Cache-Control allows (Google's tiles: private,
	// max-age 4 h, must-revalidate); expired ones are reused only after revalidation. Drop them
	// at start so that nothing outlives its lifetime on disk.
	if (const std::shared_ptr<CesiumAsync::ICacheDatabase>& Cache = getCacheDatabase())
	{
		UE_LOG(LogAzosIG, Display, TEXT("Cesium request cache: expired answers %s"), Cache->prune() ? TEXT("removed") : TEXT("could not be removed"));
	}
	FString Token;
	const bool bHaveToken = ReadSecret(IonTokenEnvironmentVariable, IonTokenField, IonTokenMinChars, IonTokenMaxChars, TEXT("-_."),
		TEXT("a Cesium ion access token"), Token, TokenSource);
	FString Asked;
	if (!FParse::Value(FCommandLine::Get(), WorldOption, Asked))
	{
		Asked = ReadConfigString(WorldField);
	}
	Asked = Asked.TrimStartAndEnd().ToLower();
	if (!Asked.IsEmpty() && Asked != WorldCesium && Asked != WorldGoogle && Asked != WorldFlat)
	{
		UE_LOG(LogAzosIG, Warning, TEXT("\"%s\" must be \"cesium\", \"google\" or \"flat\" (ignored)"), WorldField);
		Asked.Reset();
	}
	if (Asked.IsEmpty())
	{
		Asked = bHaveToken ? WorldCesium : WorldFlat;
	}
	UE_LOG(LogAzosIG, Display, TEXT("World: %s (Cesium ion token: %s)"), *Asked, bHaveToken ? *FString::Printf(TEXT("from %s"), *TokenSource) : TEXT("none"));
	EWorldKind Kind = EWorldKind::Flat;
	FString Key;
	if (Asked == WorldFlat)
	{
		FlatReason = TEXT("igWorld flat");
	}
	else if (Asked == WorldCesium)
	{
		if (bHaveToken)
		{
			Kind = EWorldKind::Cesium;
		}
		else
		{
			FlatReason = TEXT("igWorld cesium but no cesiumIonToken: see README");
			UE_LOG(LogAzosIG, Warning, TEXT("The Cesium world needs \"%s\" in groundstation/local_config.json (or %s): flat ground"), IonTokenField,
				IonTokenEnvironmentVariable);
		}
	}
	else
	{
		bHaveKey = ReadGoogleKey(Key);
		UE_LOG(LogAzosIG, Display, TEXT("Google Map Tiles key: %s"), bHaveKey ? *FString::Printf(TEXT("from %s"), *KeySource) : TEXT("none (flat ground)"));
		if (bHaveKey)
		{
			Kind = EWorldKind::Google;
		}
		else
		{
			FlatReason = TEXT("igWorld google but no googleMapTilesKey: see README");
		}
	}
	if (bHaveKey)
	{
		FString MonthlySource;
		FString DailySource;
		const int32 MonthlyCap =
			ReadCap(MonthlyCapField, MonthlyCapOption, MonthlyCapEnvironmentVariable, FAzosTileBudget::DefaultMonthlyCap, MonthlySource);
		const int32 DailyCap = ReadCap(DailyCapField, DailyCapOption, DailyCapEnvironmentVariable, FAzosTileBudget::NoLimit, DailySource);
		UE_LOG(LogAzosIG, Display, TEXT("Google 3D Tiles caps: month %d (%s), day %s (%s)"), MonthlyCap, *MonthlySource,
			DailyCap < 0 ? TEXT("none") : *FString::FromInt(DailyCap), *DailySource);
		Budget.Start(MonthlyCap, DailyCap);
		if (Budget.IsExhausted())
		{
			bGoogleCapped = true;
			UE_LOG(LogAzosIG, Warning, TEXT("Google 3D Tiles off: %s; flat ground"), *DescribeLimit());
			Kind = EWorldKind::Flat;
		}
	}
	SetupWorld(Kind, Kind == EWorldKind::Cesium ? Token : Key);
	Key.Reset();
	Token.Reset();
	if (!Link.Open(CigiPort))
	{
		UE_LOG(LogAzosIG, Error, TEXT("The IG cannot receive the host's frames; start it with -CigiPort=<free port>"));
	}
}

void AAzosIGDirector::EndPlay(const EEndPlayReason::Type Reason)
{
	if (Displays != nullptr)
	{
		Displays->Shutdown();
	}
	if (GuidePage != nullptr)
	{
		GuidePage->Shutdown();
	}
	Link.Close();
	RemoveCollisionCameras();
	OnCesium3DTilesetLoadFailure.RemoveAll(this);
	OnCesiumRasterOverlayLoadFailure.RemoveAll(this);
	Budget.Stop();
	FAzosTileBudget::Unhook();
	Super::EndPlay(Reason);
}

void AAzosIGDirector::SetupWorld(EWorldKind Kind, const FString& Secret)
{
	UWorld* World = GetWorld();
	Georeference = ACesiumGeoreference::GetDefaultGeoreference(this);
	WorldKind = Kind;
	if (Kind == EWorldKind::Google)
	{
		CreateTileset(Secret);
	}
	else if (Kind == EWorldKind::Cesium)
	{
		CreateCesiumWorld(Secret);
	}
	if (Tileset == nullptr)
	{
		EnableFlatGround();
	}
	FActorSpawnParameters Params;
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	Environment = World->SpawnActor<AAzosEnvironment>(Params);
	Ownship = World->SpawnActor<AAzosHelicopter>(Params);
	if (Ownship != nullptr)
	{
		Ownship->SetSoundEnabled(bAudio);
		Ownship->SetVolume(Volume);
		CreateDisplays();
	}
	ApplyOrigin();
}

void AAzosIGDirector::CreateDisplays()
{
	const TArray<TPair<FString, UMeshComponent*>> Screens = Ownship->GetScreens();
	if (!DisplaySettings.bEnabled || Screens.IsEmpty())
	{
		UE_LOG(LogAzosIG, Display, TEXT("Cockpit displays: %s"), DisplaySettings.bEnabled ? TEXT("the model has no screens") : TEXT("off"));
		return;
	}
	Displays = NewObject<UAzosCockpitDisplays>(this);
	Displays->Configure(DisplaySettings);
	for (const TPair<FString, UMeshComponent*>& S : Screens)
	{
		Displays->AddScreen(S.Key, S.Value);
	}
	UE_LOG(LogAzosIG, Display, TEXT("Cockpit displays: %d screens, %d pages from %s on %s at %d Hz"), Displays->NumScreens(), Displays->NumPages(),
		*DisplaySettings.UrlPattern, DisplaySettings.Port > 0 ? *FString::Printf(TEXT("port %d (set)"), DisplaySettings.Port) : TEXT("the port the simulator gives over CIGI"),
		DisplaySettings.RateHz);
}

void AAzosIGDirector::UpdateGuidePage(double Now, bool bHostUp, int32 Port)
{
	if (!bGuideWanted)
	{
		return;
	}
	if (GuidePage == nullptr)
	{
		// sized as the window once it has one: the page's type follows its height
		FIntPoint Window(0, 0);
		if (GEngine != nullptr && GEngine->GameViewport != nullptr && GEngine->GameViewport->Viewport != nullptr)
		{
			Window = GEngine->GameViewport->Viewport->GetSizeXY();
		}
		if (Window.X <= 0 || Window.Y <= 0)
		{
			return;
		}
		const int32 H = FMath::Min(Window.Y, GuideMaxHeightPx);
		const FIntPoint Size(FMath::Max(1, FMath::RoundToInt(static_cast<double>(H) * Window.X / Window.Y)), H);
		GuideSettings.bEnabled = true;
		GuideSettings.UrlPattern = GuideUrl;
		GuideSettings.Title = GuideTitle;
		GuideSettings.bTransparent = true;
		GuideSettings.RateHz = GuideRateHz;
		GuideSettings.Port = 0;
		GuidePage = NewObject<UAzosCockpitDisplays>(this);
		GuidePage->Configure(GuideSettings);
		GuidePage->AddPicture(GuidePageName, Size);
		UE_LOG(LogAzosIG, Display, TEXT("Pilot guidance overlay: %s, %d x %d at %d Hz (-AzosOverlay=0: off)"), *GuideSettings.UrlPattern, Size.X, Size.Y,
			GuideRateHz);
	}
	GuidePage->Update(Now, Link.GetHostIp(), Port, bHostUp, true);
}

void AAzosIGDirector::DrawGuidePage(UCanvas* Canvas)
{
	UTextureRenderTarget2D* Picture = GuidePage != nullptr ? GuidePage->GetPicture(GuidePageName) : nullptr;
	if (Picture == nullptr || Picture->GetResource() == nullptr)
	{
		return;
	}
	// the page's picture: Slate draws it with its colours already multiplied by their alpha
	FCanvasTileItem Tile(FVector2D(0.0, 0.0), Picture->GetResource(), FVector2D(Canvas->ClipX, Canvas->ClipY), FLinearColor::White);
	Tile.BlendMode = SE_BLEND_AlphaComposite;
	Canvas->DrawItem(Tile);
}

void AAzosIGDirector::CreateTileset(const FString& Key)
{
	Tileset = GetWorld()->SpawnActor<ACesium3DTileset>();
	if (Tileset == nullptr)
	{
		UE_LOG(LogAzosIG, Error, TEXT("Cannot spawn the Cesium tileset: flat ground"));
		return;
	}
	FlatGround->SetVisibility(false);
	{
		Tileset->SetTilesetSource(ETilesetSource::FromUrl);
		if (bKeyInUrl)
		{
			// Fallback for services that refuse the header; Cesium may log failing URLs, key included.
			Tileset->SetUrl(TilesetUrl + TEXT("?key=") + Key);
		}
		else
		{
			TMap<FString, FString> Headers;
			Headers.Add(KeyHeader, Key);
			Tileset->SetRequestHeaders(Headers);
			Tileset->SetUrl(TilesetUrl);
		}
		ApplyTileLoading(Tileset, GoogleLoading);
		Tileset->SetCreatePhysicsMeshes(false);
		Tileset->ShowCreditsOnScreen = true; // Google's attribution
		OnCesium3DTilesetLoadFailure.RemoveAll(this);
		OnCesium3DTilesetLoadFailure.AddUObject(this, &AAzosIGDirector::OnTilesetLoadFailure);
	}
	SetTilesFrozen(bFrozenView && PendingShot.IsEmpty());
}

void AAzosIGDirector::ApplyTileLoading(ACesium3DTileset* T, const FTileLoading& L)
{
	T->SetMaximumScreenSpaceError(L.ScreenSpaceError);
	T->PreloadAncestors = L.bPreload;
	T->PreloadSiblings = L.bPreload;
	T->ForbidHoles = false;
	T->EnableFogCulling = true;
	T->MaximumSimultaneousTileLoads = L.SimultaneousLoads;
	if (!L.bPreload)
	{
		T->LoadingDescendantLimit = NoKickDescendantLimit;
	}
	if (L.MaxLoadKm > 0.0)
	{
		// the tileset adds its active excluders when it starts loading (first tick)
		UAzosTileExcluder* X = NewObject<UAzosTileExcluder>(T, TEXT("MaxLoadDistance"));
		X->MaxDistanceCm = L.MaxLoadKm * 1000.0 * CmPerM;
		X->Viewer = LastCameraLocation;
		T->AddInstanceComponent(X);
		X->RegisterComponent();
		Excluders.Add(X);
	}
}

void AAzosIGDirector::SetTilesFrozen(bool bFrozen)
{
	bTilesFrozen = bFrozen;
	for (ACesium3DTileset* T : { Tileset, Buildings })
	{
		if (T != nullptr)
		{
			T->SuspendUpdate = bFrozen;
		}
	}
}

void AAzosIGDirector::CreateCesiumWorld(const FString& Token)
{
	OnCesium3DTilesetLoadFailure.RemoveAll(this);
	OnCesium3DTilesetLoadFailure.AddUObject(this, &AAzosIGDirector::OnTilesetLoadFailure);
	OnCesiumRasterOverlayLoadFailure.RemoveAll(this);
	OnCesiumRasterOverlayLoadFailure.AddUObject(this, &AAzosIGDirector::OnImageryLoadFailure);
	// The token goes only to these run-time actors (never saved): no Cesium ion server asset or
	// project setting holds it.
	// Physics meshes: the terrain answers the HOT line traces and stops the cameras; the buildings
	// stop the cameras only (BuildingCollision), they are no ground contact for the simulator.
	auto Spawn = [&](int64 Asset, bool bPhysics) -> ACesium3DTileset*
	{
		ACesium3DTileset* T = GetWorld()->SpawnActor<ACesium3DTileset>();
		if (T != nullptr)
		{
			T->SetTilesetSource(ETilesetSource::FromCesiumIon);
			T->SetIonAccessToken(Token);
			T->SetIonAssetID(Asset);
			if (bLowTileEverywhere)
			{
				ApplyTileLoading(T, GoogleLoading);
			}
			else
			{
				T->SetMaximumScreenSpaceError(ScreenSpaceError);
			}
			T->SetCreatePhysicsMeshes(bPhysics);
			// Cesium's credit line, one line, the smallest form the providers allow
			// (docs/icd/cigi-ig.md, Attribution): the Cesium ion logo (always), "(c) OpenStreetMap
			// contributors" of the buildings on screen; Cesium World Terrain's sources behind the
			// "Data attribution" link, as Cesium ion marks them (collapsible)
			T->ShowCreditsOnScreen = Asset == IonOsmBuildingsAsset;
		}
		return T;
	};
	Tileset = Spawn(IonWorldTerrainAsset, true);
	if (Tileset == nullptr)
	{
		UE_LOG(LogAzosIG, Error, TEXT("Cannot spawn the Cesium World Terrain tileset: flat ground"));
		FlatReason = TEXT("cannot spawn the Cesium tilesets");
		return;
	}
	FlatGround->SetVisibility(false);
	Imagery = NewObject<UCesiumIonRasterOverlay>(Tileset, TEXT("Imagery"));
	if (Imagery != nullptr)
	{
		Imagery->IonAssetID = IonBingAerialAsset;
		Imagery->IonAccessToken = Token;
		// sharper ground near the camera: finer imagery levels and larger textures per tile
		Imagery->SetMaximumScreenSpaceError(ImageryScreenSpaceError);
		Imagery->SetMaximumTextureSize(ImageryTextureSize);
		// Bing Maps' terms want its logo and the imagery copyrights on screen; the property is protected
		if (FBoolProperty* Credits = FindFProperty<FBoolProperty>(UCesiumRasterOverlay::StaticClass(), TEXT("ShowCreditsOnScreen")))
		{
			Credits->SetPropertyValue_InContainer(Imagery, true);
		}
		Tileset->AddInstanceComponent(Imagery);
		Imagery->RegisterComponent(); // active: it adds itself to the tileset
	}
	Buildings = Spawn(IonOsmBuildingsAsset, bBuildingCollision);
	SetTilesFrozen(bFrozenView && PendingShot.IsEmpty());
}

void AAzosIGDirector::DropWorld()
{
	OnCesium3DTilesetLoadFailure.RemoveAll(this);
	OnCesiumRasterOverlayLoadFailure.RemoveAll(this);
	if (Buildings != nullptr)
	{
		Buildings->Destroy();
		Buildings = nullptr;
	}
	Imagery = nullptr; // owned by the tileset, as are the excluders
	Excluders.Reset();
	if (Tileset != nullptr)
	{
		Tileset->Destroy();
		Tileset = nullptr;
	}
	// The tiles' answers will not come: start the height queries and the datum afresh.
	HotSlots.Reset();
	bOwnGroundValid = false;
	bDatumInFlight = false;
	bDatumKnown = false;
	EnableFlatGround();
}

void AAzosIGDirector::UpdateWorldFailures()
{
	if (bImagerySwitch && Imagery != nullptr)
	{
		bImagerySwitch = false;
		bImageryFallback = true;
		Imagery->IonAssetID = IonSentinel2Asset;
		Imagery->Refresh();
	}
	if (bTilesFailed && Tileset != nullptr && !bWorldDropped)
	{
		bWorldDropped = true;
		FlatReason = WorldKind == EWorldKind::Cesium ? TEXT("Cesium ion World Terrain failed to load: see the log")
													 : TEXT("Google 3D Tiles failed to load: see the log");
		DropWorld();
	}
	if (bBuildingsFailed && Buildings != nullptr)
	{
		Buildings->Destroy();
		Buildings = nullptr;
	}
}

void AAzosIGDirector::EnableFlatGround()
{
	if (FlatGround->GetStaticMesh() == nullptr)
	{
		UStaticMesh* Plane = AzosAssets::EngineMesh(TEXT("/Engine/BasicShapes/Plane.Plane"));
		if (Plane == nullptr)
		{
			return;
		}
		FlatGround->SetStaticMesh(Plane);
		FlatGround->SetMaterial(0, AzosAssets::Paint(this, FLinearColor(0.16f, 0.22f, 0.12f), 0.9f));
		FlatGround->SetRelativeScale3D(FVector(FlatGroundSizeM / EnginePlaneSizeM));
	}
	FlatGround->SetVisibility(true);
}

void AAzosIGDirector::StopGoogleTiles()
{
	bGoogleCapped = true;
	UE_LOG(LogAzosIG, Warning, TEXT("Google 3D Tiles stopped: %s; flat ground"), *DescribeLimit());
	DropWorld();
}

void AAzosIGDirector::UpdateTileBudget(double Now)
{
	if (!bHaveKey)
	{
		return;
	}
	Budget.Tick(Now);
	if (Tileset != nullptr && Budget.IsExhausted())
	{
		StopGoogleTiles();
	}
	else if (Tileset == nullptr && bGoogleCapped && !bWorldDropped && !Budget.IsExhausted())
	{
		FString Key;
		if (ReadGoogleKey(Key))
		{
			UE_LOG(LogAzosIG, Display, TEXT("Google 3D Tiles back on (new UTC day or month)"));
			bGoogleCapped = false;
			bDatumKnown = false;
			bTilesFailed = false;
			HotSlots.Reset();
			bOwnGroundValid = false;
			CreateTileset(Key);
		}
		Key.Reset();
	}
}

FString AAzosIGDirector::DescribeLimit() const
{
	switch (Budget.GetLimit())
	{
	case FAzosTileBudget::ELimit::MonthlyDisabled:
		return TEXT("DISABLED (googleTilesMonthlyCap 0)");
	case FAzosTileBudget::ELimit::DailyDisabled:
		return TEXT("DISABLED (googleTilesDailyCap 0)");
	case FAzosTileBudget::ELimit::Monthly:
		return FString::Printf(TEXT("MONTHLY CAP REACHED (%lld / %d tiles this month, UTC; until the 1st of next month)"), Budget.GetMonth(),
			Budget.GetMonthlyCap());
	case FAzosTileBudget::ELimit::Daily:
		return FString::Printf(TEXT("DAILY CAP REACHED (%lld / %d tiles today, UTC; until 00:00 UTC)"), Budget.GetToday(), Budget.GetDailyCap());
	default:
		return FString();
	}
}

FString AAzosIGDirector::GetWorldLine() const
{
	// The Cesium world: Cesium's own credit line is the attribution (nothing else on screen)
	if (!bHaveKey)
	{
		return FString();
	}
	const FString Daily = Budget.GetDailyCap() < 0 ? FString(TEXT("no cap")) : FString::Printf(TEXT("cap %d"), Budget.GetDailyCap());
	const FString Totals = FString::Printf(TEXT("Google 3D Tiles (UTC): today %lld (%s), month %lld (cap %d)"), Budget.GetToday(), *Daily,
		Budget.GetMonth(), Budget.GetMonthlyCap());
	if (bGoogleCapped)
	{
		return FString::Printf(TEXT("GOOGLE 3D TILES %s: flat ground. %s. Caps: groundstation/local_config.json"), *DescribeLimit(), *Totals);
	}
	return Totals;
}

double AAzosIGDirector::Geoid() const
{
	if (Host.bGeoidKnown)
	{
		return Host.GeoidM;
	}
	return (Tileset != nullptr && bDatumKnown) ? DatumM : 0.0;
}

void AAzosIGDirector::ApplyOrigin()
{
	const double N = Geoid();
	if (Host.OriginLat == AppliedLat && Host.OriginLon == AppliedLon && Host.OriginElevM == AppliedElev && N == AppliedGeoid)
	{
		return;
	}
	const bool bMoved = Host.OriginLat != AppliedLat || Host.OriginLon != AppliedLon || Host.OriginElevM != AppliedElev;
	AppliedLat = Host.OriginLat;
	AppliedLon = Host.OriginLon;
	AppliedElev = Host.OriginElevM;
	AppliedGeoid = N;
	const FVector Origin(Host.OriginLon, Host.OriginLat, Host.OriginElevM + N);
	if (Georeference != nullptr)
	{
		Georeference->SetOriginLongitudeLatitudeHeight(Origin);
	}
	GlobeAnchor->MoveToLongitudeLatitudeHeight(Origin);
	GlobeAnchor->SetEastSouthUpRotation(FQuat::Identity);
	if (bMoved)
	{
		UE_LOG(LogAzosIG, Display, TEXT("Origin %.6f %.6f, %.1f m MSL"), Host.OriginLat, Host.OriginLon, Host.OriginElevM);
		if (!Host.bGeoidKnown)
		{
			bDatumKnown = false; // fit the datum again at the new origin
			DatumNextTry = 0.0;
		}
		HotSlots.Reset();
		bOwnGroundValid = false;
	}
}

void AAzosIGDirector::UpdateDatum(double Now)
{
	if (Tileset == nullptr || Host.bGeoidKnown || bDatumKnown || bDatumInFlight || Now < DatumNextTry)
	{
		return;
	}
	DatumLat = Host.OriginLat;
	DatumLon = Host.OriginLon;
	DatumElev = Host.OriginElevM;
	bDatumInFlight = true;
	TArray<FVector> Points;
	Points.Add(FVector(DatumLon, DatumLat, 0.0));
	Tileset->SampleHeightMostDetailed(Points, FCesiumSampleHeightMostDetailedCallback::CreateUObject(this, &AAzosIGDirector::OnDatumSampled));
}

void AAzosIGDirector::OnDatumSampled(ACesium3DTileset* /*Tiles*/, const TArray<FCesiumSampleHeightResult>& Results, const TArray<FString>& /*Warnings*/)
{
	bDatumInFlight = false;
	if (DatumLat != Host.OriginLat || DatumLon != Host.OriginLon || DatumElev != Host.OriginElevM)
	{
		return; // the origin moved meanwhile: ask again
	}
	if (Results.Num() == 1 && Results[0].SampleSuccess)
	{
		DatumM = Results[0].LongitudeLatitudeHeight.Z - DatumElev;
		bDatumKnown = true;
		UE_LOG(LogAzosIG, Display, TEXT("Datum: tiles at the origin %.2f m above the ellipsoid, origin %.2f m MSL: mean sea level %.2f m above the ellipsoid"),
			Results[0].LongitudeLatitudeHeight.Z, DatumElev, DatumM);
	}
	else
	{
		DatumNextTry = FPlatformTime::Seconds() + DatumRetryS;
		UE_LOG(LogAzosIG, Warning, TEXT("Datum: no tile height at the origin yet (trying again in %.0f s)"), DatumRetryS);
	}
}

void AAzosIGDirector::OnTilesetLoadFailure(const FCesium3DTilesetLoadFailureDetails& Details)
{
	// The messages are not logged: they may contain a request URL (with the key or token). The
	// status code of the failed request is in the message ("Received status code 404 for ..."); the
	// details' own code can be that of an earlier, successful request.
	int32 Status = static_cast<int32>(Details.HttpStatusCode);
	const TCHAR* const StatusTag = TEXT("status code ");
	const int32 At = Details.Message.Find(StatusTag);
	if (At != INDEX_NONE)
	{
		const int32 Parsed = FCString::Atoi(*Details.Message.Mid(At + FCString::Strlen(StatusTag), 3));
		Status = Parsed > 0 ? Parsed : Status;
	}
	if (Buildings != nullptr && Details.Tileset.Get() == Buildings)
	{
		if (!bBuildingsFailed)
		{
			UE_LOG(LogAzosIG, Error, TEXT("Cesium OSM Buildings failed to load (HTTP %d): the world goes on without buildings"), Status);
		}
		bBuildingsFailed = true;
		return;
	}
	if (Tileset == nullptr || Details.Tileset.Get() != Tileset)
	{
		return;
	}
	if (!bTilesFailed)
	{
		if (WorldKind == EWorldKind::Cesium)
		{
			UE_LOG(LogAzosIG, Error, TEXT("Cesium World Terrain failed to load (HTTP %d): check cesiumIonToken (scope assets:read) and that the account has the asset; flat ground"),
				Status);
		}
		else
		{
			UE_LOG(LogAzosIG, Error, TEXT("Google Photorealistic 3D Tiles failed to load (HTTP %d): check the key and its API restrictions, that the Map Tiles API is enabled with billing in its project, and that the billing account is outside the EEA (no 3D tiles there since July 2025); flat ground"),
				Status);
		}
	}
	bTilesFailed = true;
}

void AAzosIGDirector::OnImageryLoadFailure(const FCesiumRasterOverlayLoadFailureDetails& Details)
{
	if (Imagery == nullptr || Details.Overlay.Get() != Imagery)
	{
		return;
	}
	if (!bImageryFallback && !bImagerySwitch)
	{
		UE_LOG(LogAzosIG, Warning, TEXT("Bing Maps Aerial imagery failed to load from Cesium ion (HTTP %d): Sentinel-2 instead"),
			static_cast<int32>(Details.HttpStatusCode));
		bImagerySwitch = true;
	}
	else if (bImageryFallback)
	{
		UE_LOG(LogAzosIG, Error, TEXT("Sentinel-2 imagery failed to load from Cesium ion (HTTP %d): terrain without imagery"),
			static_cast<int32>(Details.HttpStatusCode));
	}
}

bool AAzosIGDirector::TraceGround(double Lat, double Lon, double& OutEllipsoidM) const
{
	if (Tileset == nullptr || Georeference == nullptr || WorldKind != EWorldKind::Cesium || FPlatformTime::Seconds() < TestHoleUntil)
	{
		return false;
	}
	const FVector Top = Georeference->TransformLongitudeLatitudeHeightPositionToUnreal(FVector(Lon, Lat, TraceTopM));
	const FVector Bottom = Georeference->TransformLongitudeLatitudeHeightPositionToUnreal(FVector(Lon, Lat, TraceBottomM));
	FCollisionQueryParams Query(SCENE_QUERY_STAT(AzosHot), false);
	Query.AddIgnoredActor(this);
	if (Ownship != nullptr)
	{
		Query.AddIgnoredActor(Ownship);
	}
	if (Buildings != nullptr)
	{
		Query.AddIgnoredActor(Buildings); // the ground, not the roofs
	}
	FHitResult Hit;
	if (!GetWorld()->LineTraceSingleByChannel(Hit, Top, Bottom, ECC_Visibility, Query))
	{
		return false;
	}
	OutEllipsoidM = Georeference->TransformUnrealPositionToLongitudeLatitudeHeight(Hit.ImpactPoint).Z;
	return true;
}

void AAzosIGDirector::ServiceHot(const TArray<FAzosHotAsk>& Requests)
{
	for (const FAzosHotAsk& Ask : Requests)
	{
		const AzosCigi::FHotReq& R = Ask.Req;
		FHotSlot& Slot = HotSlots.FindOrAdd(R.Id);
		Slot.Lat = R.Lat;
		Slot.Lon = R.Lon;
		Slot.Alt = R.Alt;
		Slot.Type = R.Type;
		Slot.HostFrame = Ask.HostFrame;
		if (Slot.bInFlight)
		{
			Slot.LsnSince |= static_cast<uint16>(1u << (Ask.HostFrame & 0x0Fu));
		}
		if (R.Coord != 0)
		{
			Slot.bReady = true; // entity-relative requests are outside the subset
			Slot.bValid = false;
			continue;
		}
		if (Tileset == nullptr)
		{
			// flat ground at the origin's elevation
			Slot.HeightEllipsoidM = Host.OriginElevM + Geoid();
			Slot.bValid = true;
			Slot.bReady = true;
			continue;
		}
		if (R.Id == HotOwnship)
		{
			const double Now = FPlatformTime::Seconds();
			const double DN = (R.Lat - OwnAskLat) * MetresPerDegree;
			const double DE = (R.Lon - OwnAskLon) * MetresPerDegree * FMath::Cos(FMath::DegreesToRadians(R.Lat));
			if (!bHaveOwnAsk)
			{
				// the first place asked (an IG that comes to an aircraft already flying gets no start
				// check): the tiles there are coarse at first, a coarse tile can stand hundreds of
				// metres above the ground, and an answer from it ends the flight
				bHotHold = true;
				HotHoldSince = Now;
				HotHeldS = 0.0;
				Slot.bTracedSince = Slot.bInFlight;
				UE_LOG(LogAzosIG, Display, TEXT("Ground: terrain answers wait for the tiles where the aircraft is"));
			}
			else if (FMath::Sqrt(DN * DN + DE * DE) > HotJumpM)
			{
				bHotHold = true; // a jump: the tiles there are coarse for a while
				HotHoldSince = Now;
				HotHeldS = 0.0;
				Slot.bTracedSince = Slot.bInFlight; // a sampling still running is for the old place
				UE_LOG(LogAzosIG, Display, TEXT("Ground: the ownship jumped %.1f km; terrain answers wait for the tiles there"),
					FMath::Sqrt(DN * DN + DE * DE) / 1000.0);
			}
			bHaveOwnAsk = true;
			OwnAskLat = R.Lat;
			OwnAskLon = R.Lon;
			if (bHotHold)
			{
				const double Held = HotHeldS;
				if (Held < HotHoldMinS || (TilesLoadedPct() < 100.0f && Held < HotHoldMaxS))
				{
					Slot.bReady = false;
					continue;
				}
				bHotHold = false;
				UE_LOG(LogAzosIG, Display, TEXT("Ground: terrain answers again after %.1f s (tiles %.0f %% loaded)"), Held, TilesLoadedPct());
			}
		}
		// the terrain drawn, at once (answers the request of this frame) ...
		double H = 0.0;
		if (TraceGround(R.Lat, R.Lon, H))
		{
			Slot.HeightEllipsoidM = H;
			Slot.bValid = true;
			Slot.bReady = true;
			Slot.bTracedSince = Slot.bInFlight;
			++HotTraced;
			if (R.Id == HotOwnship)
			{
				bOwnGroundValid = true;
				OwnGroundEllipsoidM = H;
			}
			continue;
		}
		// ... or, where it has no physics mesh yet, the most detailed tiles (later)
		if (!Slot.bInFlight)
		{
			Slot.bInFlight = true;
			Slot.bTracedSince = false;
			Slot.AsyncHostFrame = Ask.HostFrame;
			Slot.LsnSince = 0;
			TArray<FVector> Points;
			Points.Add(FVector(R.Lon, R.Lat, 0.0));
			Tileset->SampleHeightMostDetailed(Points, FCesiumSampleHeightMostDetailedCallback::CreateUObject(this, &AAzosIGDirector::OnHotSampled, R.Id));
		}
	}
}

void AAzosIGDirector::OnHotSampled(ACesium3DTileset* /*Tiles*/, const TArray<FCesiumSampleHeightResult>& Results, const TArray<FString>& /*Warnings*/, uint16 HotId)
{
	FHotSlot* Slot = HotSlots.Find(HotId);
	if (Slot == nullptr)
	{
		return;
	}
	Slot->bInFlight = false;
	if (Slot->bTracedSince)
	{
		return; // a trace has answered a later request meanwhile
	}
	if ((Slot->LsnSince & (1u << (Slot->AsyncHostFrame & 0x0Fu))) != 0u)
	{
		return; // the host has asked again under the same 4-bit frame number: the answer would name the wrong request
	}
	++HotSampled;
	Slot->HostFrame = Slot->AsyncHostFrame;
	Slot->bReady = true;
	Slot->bValid = Results.Num() == 1 && Results[0].SampleSuccess && FPlatformTime::Seconds() >= TestHoleUntil;
	Slot->HeightEllipsoidM = Slot->bValid ? Results[0].LongitudeLatitudeHeight.Z : 0.0;
	if (HotId == HotOwnship)
	{
		bOwnGroundValid = Slot->bValid;
		OwnGroundEllipsoidM = Slot->HeightEllipsoidM;
	}
}

void AAzosIGDirector::CollectHotResponses(TArray<AzosCigi::FHotResp>& Out)
{
	const double N = Geoid();
	if (Tileset != nullptr && !Host.bGeoidKnown && !bDatumKnown)
	{
		return; // heights above mean sea level need the datum: the answers wait for its fit
	}
	for (TPair<uint16, FHotSlot>& It : HotSlots)
	{
		FHotSlot& S = It.Value;
		if (!S.bReady)
		{
			continue;
		}
		AzosCigi::FHotResp R {};
		R.Id = It.Key;
		R.Valid = S.bValid;
		R.Type = static_cast<uint8>(S.Type == 0 ? 0 : 1); // HAT or HOT
		R.HostFrameLsn = static_cast<uint8>(S.HostFrame & 0x0Fu);
		const double Terrain = S.HeightEllipsoidM - N;
		R.Height = S.Type == 0 ? S.Alt - Terrain : Terrain;
		Out.Add(R);
		S.bReady = false;
		if (It.Key == HotOwnship && Tileset == nullptr)
		{
			bOwnGroundValid = S.bValid;
			OwnGroundEllipsoidM = S.HeightEllipsoidM;
		}
	}
}

void AAzosIGDirector::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	const double Now = FPlatformTime::Seconds();
	if (DeltaSeconds > 0.0f)
	{
		FrameRate = FrameRate <= 0.0 ? 1.0 / DeltaSeconds : FMath::Lerp(FrameRate, 1.0 / DeltaSeconds, FrameRateSmoothing);
		++StatsFrames;
		StatsWorstS = FMath::Max(StatsWorstS, static_cast<double>(DeltaSeconds));
		if (bHotHold)
		{
			HotHeldS += FMath::Min(static_cast<double>(DeltaSeconds), HotHoldFrameS);
		}
	}
	if (StatsStart <= 0.0)
	{
		StatsStart = Now;
	}
	else if (Now - StatsStart >= StatsEveryS)
	{
		UE_LOG(LogAzosIG, Display,
			TEXT("Stats: %.1f fps over %.0f s, slowest frame %.1f ms, host %.1f Hz, view %s, tiles %.0f %% loaded%s, HTTP requests this run %lld (Google %lld), Google tiles today %lld month %lld%s"),
			StatsFrames / (Now - StatsStart), Now - StatsStart, StatsWorstS * 1000.0, Link.GetHostRate(), ViewName(View), TilesLoadedPct(),
			bTilesFrozen ? TEXT(" (frozen)") : TEXT(""), FAzosTileBudget::GetRunRequests(), FAzosTileBudget::GetRunGoogleRequests(), Budget.GetToday(),
			Budget.GetMonth(), Displays != nullptr ? *FString::Printf(TEXT(", cockpit displays %d of %d live"), Displays->NumLive(), Displays->NumPages()) : TEXT(""));
		if (Tileset != nullptr && Link.HasHost())
		{
			// the solid scenery over the same time: how near the skids came to the drawn terrain (negative:
			// under it), frames without terrain under the ownship, hull contacts seen and reported
			UE_LOG(LogAzosIG, Display,
				TEXT("Solid: lowest skids %s above the drawn terrain, drawn never lower than %s, %d frames without terrain under the ownship%s, hull segments %d, contact frames %lld, contacts reported %lld, %d frames under a roof%s"),
				StatsMinClearM < TNumericLimits<double>::Max() ? *FString::Printf(TEXT("%.2f m"), StatsMinClearM) : TEXT("-"),
				StatsMinDrawnM < TNumericLimits<double>::Max() ? *FString::Printf(TEXT("%.2f m"), StatsMinDrawnM) : TEXT("-"), StatsNoGround,
				bFallbackGround ? TEXT(" (flat ground shown)") : TEXT(""), Host.HullCount, ContactFrames, ContactsReported, StatsUnderRoof,
				bCover ? TEXT(", picture covered (loading scenery)") : TEXT(""));
		}
		StatsMinClearM = TNumericLimits<double>::Max();
		StatsMinDrawnM = TNumericLimits<double>::Max();
		StatsNoGround = 0;
		StatsUnderRoof = 0;
		for (UAzosTileExcluder* X : Excluders)
		{
			if (IsValid(X))
			{
				UE_LOG(LogAzosIG, Display, TEXT("Max load distance %.1f km (%s): %lld tile visits, %lld left out; nearest bound %.2f km, largest radius %.0f km"),
					X->MaxDistanceCm / (1000.0 * CmPerM), *GetNameSafe(X->GetOwner()), X->Checked, X->Excluded, X->NearestCm / (1000.0 * CmPerM),
					X->LargestCm / (1000.0 * CmPerM));
				X->ResetCounts();
			}
		}
		StatsStart = Now;
		StatsFrames = 0;
		StatsWorstS = 0.0;
	}

	UpdateWorldFailures();
	UpdateTileBudget(Now);
	TArray<FAzosHotAsk> Requests;
	Link.Poll(Host, Requests);
	ApplyOrigin();
	UpdateDatum(Now);
	ServiceHot(Requests);

	if (Environment != nullptr)
	{
		Environment->ApplyHostState(Host, Geoid());
	}
	if (Ownship != nullptr)
	{
		Ownship->ApplyHostState(Host, Now, Geoid(), bOwnGroundValid ? OwnGroundEllipsoidM : std::numeric_limits<double>::quiet_NaN(), DeltaSeconds);
		if (Environment != nullptr)
		{
			Ownship->SetWetness(Environment->GetRain());
		}
		UpdateCollisionCameras();
		UpdateContacts(Now); // where the simulator has the aircraft, before it is drawn clear of the ground
		GuardOwnship();
	}
	UpdateStartCheck(Now);
	UpdateFallbackGround(Now);
	UpdateCrash(Now);
	UpdateObstacles(Now);
	UpdateRoute(Now);
	if (FlatGround->IsVisible() && Georeference != nullptr && Ownship != nullptr)
	{
		// under the ownship, at the origin's elevation (or the simulator's ground where the terrain is
		// missing): the Earth curves away from a fixed plane
		const FVector P = Ownship->GetLonLatMsl();
		const FVector At = Georeference->TransformLongitudeLatitudeHeightPositionToUnreal(FVector(P.X, P.Y, FlatGroundMslM() + Geoid()));
		FlatGround->SetWorldLocationAndRotation(At, Georeference->ComputeEastSouthUpToUnrealTransformation(At).Rotator());
	}
	HandleInput(DeltaSeconds);
	UpdateScreenshots(Now);
	UpdateCamera(DeltaSeconds);
	UpdateVisionCamera(Now); // where the ownship is drawn now
	UpdateAural(Now);
	UpdateMonitor();
	if (Displays != nullptr && Ownship != nullptr)
	{
		const bool bHostUp = Link.HasHost() && Now - Link.GetLastMessageTime() < DisplayHostTimeoutS;
		const bool bNear = View == EView::Cockpit || FVector::Dist(LastCameraLocation, Ownship->GetActorLocation()) < DisplayNearM * CmPerM;
		// a set port wins; otherwise the simulator's own (System web server component), forgotten
		// when it goes silent: the next simulator may serve on another port
		Host.HttpPort = bHostUp ? Host.HttpPort : 0;
		const int32 Port = DisplaySettings.Port > 0 ? DisplaySettings.Port : Host.HttpPort;
		Displays->Update(Now, Link.GetHostIp(), Port, bHostUp, bNear);
	}
	{
		const bool bHostUp = Link.HasHost() && Now - Link.GetLastMessageTime() < DisplayHostTimeoutS;
		UpdateGuidePage(Now, bHostUp, DisplaySettings.Port > 0 ? DisplaySettings.Port : (bHostUp ? Host.HttpPort : 0));
	}
	for (UAzosTileExcluder* X : Excluders)
	{
		if (IsValid(X))
		{
			X->Viewer = LastCameraLocation;
		}
	}

	// One IG frame: Start of Frame, the IG state and the HOT answers that are ready
	if (Link.HasHost())
	{
		TArray<AzosCigi::FHotResp> Responses;
		CollectHotResponses(Responses);
		// requests go one at a time, each kept for a few messages
		if (RequestHold > 0)
		{
			--RequestHold;
		}
		else if (RequestQueue.Num() > 0)
		{
			++RequestSerial;
			RequestCode = RequestQueue[0];
			RequestQueue.RemoveAt(0);
			RequestHold = RequestHoldFrames;
			UE_LOG(LogAzosIG, Display, TEXT("Request %d to the simulator (sent)"), static_cast<int32>(RequestCode));
		}
		Link.SendFrame(IgFrame++, Responses, IgState(), SpotEvent(), bContact ? &Contact : nullptr);
	}
	if (QuitAt > 0.0 && Now >= QuitAt)
	{
		QuitAt = -1.0;
		if (APlayerController* PC = GetWorld()->GetFirstPlayerController())
		{
			UE_LOG(LogAzosIG, Display, TEXT("Quit from the menu"));
			PC->ConsoleCommand(TEXT("quit"));
		}
	}
}

void AAzosIGDirector::HandleInput(float Dt)
{
	MouseX = MouseY = Wheel = 0.0f;
	APlayerController* PC = GetWorld()->GetFirstPlayerController();
	if (PC == nullptr)
	{
		return;
	}
	HandleMenu(PC); // Esc, the controller's menu presses, and the menu's keys and mouse
	const bool bKeys = !Menu.IsOpen();
	if (bKeys)
	{
		PC->GetInputMouseDelta(MouseX, MouseY);
		Wheel = PC->GetInputAnalogKeyState(EKeys::MouseWheelAxis);
		const FKey ViewKeys[] = { EKeys::One, EKeys::Two, EKeys::Three, EKeys::Four, EKeys::Five };
		for (int32 I = 0; I < static_cast<int32>(UE_ARRAY_COUNT(ViewKeys)); ++I)
		{
			if (PC->WasInputKeyJustPressed(ViewKeys[I]))
			{
				View = static_cast<EView>(I);
				bLocalView = true;
				bFreeInit = false;
			}
		}
		if (PC->WasInputKeyJustPressed(EKeys::Zero))
		{
			bLocalView = false;
			View = Host.View;
		}
		if (PC->WasInputKeyJustPressed(EKeys::C))
		{
			HeadYaw = HeadPitch = 0.0f;
			CockpitZoom = 1.0f;
			SetGlance(false, TEXT("C key"));
		}
		// M: acknowledge MASTER WARNING and MASTER CAUTION (as the ground station's M key)
		if (PC->WasInputKeyJustPressed(EKeys::M))
		{
			Request(ERequest::Acknowledge);
		}
		// I: the vision camera's picture on and off (as the controller's R3)
		if (PC->WasInputKeyJustPressed(EKeys::I))
		{
			SetVisionCamera(!bVisionCamera, TEXT("I key"));
		}
	}
	if (PC->WasInputKeyJustPressed(EKeys::H))
	{
		bHud = !bHud;
	}
	// F1: the controls and help card over the picture (as F1 in the ground station's windows)
	if (PC->WasInputKeyJustPressed(EKeys::F1) && !Menu.IsOpen() && Host.bHaveAids && Host.Aids.bRequests && Host.Aids.bGuide)
	{
		Request(ERequest::Help);
	}
	// P: glance at the panel and back (cockpit view); a press held the host's hold time or longer
	// that started the glance ends it on release (as the ground station's P key)
	const double KeyNow = FPlatformTime::Seconds();
	if (bKeys && PC->WasInputKeyJustPressed(EKeys::P) && View == EView::Cockpit && Host.bHaveGlance)
	{
		GlanceKeyAt = KeyNow;
		SetGlance(!bGlance, TEXT("P key"));
		bGlanceKeyOn = bGlance;
	}
	else if (PC->WasInputKeyJustReleased(EKeys::P) && GlanceKeyAt >= 0.0)
	{
		if (bGlanceKeyOn && KeyNow - GlanceKeyAt >= Host.GlanceHoldS)
		{
			SetGlance(false, TEXT("P key released"));
		}
		GlanceKeyAt = -1.0;
	}
	// the simulator's glance presses (controller D-pad left, "ig glance"): each one turns the view;
	// a silent or new simulator's count starts afresh (it is not a press), from the resting look
	const FString HostText = Link.GetHostText();
	if (!Link.HasHost() || KeyNow - Link.GetLastMessageTime() > HostSilentS || HostText != GlanceHost)
	{
		GlanceHost = HostText;
		Host.bHaveGlance = false;
		SeenGlanceCount = -1;
		SetGlance(false, TEXT("no simulator"));
	}
	if (Host.bHaveGlance)
	{
		if (SeenGlanceCount >= 0 && static_cast<int64>(Host.GlanceCount) != SeenGlanceCount && View == EView::Cockpit)
		{
			SetGlance(!bGlance, TEXT("simulator"));
		}
		SeenGlanceCount = static_cast<int64>(Host.GlanceCount);
	}
	// The host's view command (the controller's camera button, the ground station) wins until a key
	// chooses another view
	if (Host.ViewModeSerial != SeenViewSerial)
	{
		SeenViewSerial = Host.ViewModeSerial;
		if (View != Host.View)
		{
			UE_LOG(LogAzosIG, Display, TEXT("View: %s (simulator)"), ViewName(Host.View));
		}
		View = Host.View;
		bLocalView = false;
		bFreeInit = false;
	}
	if (View == EView::Free)
	{
		if (!bFreeInit || CameraPawn == nullptr)
		{
			FreeLocation = LastCameraLocation;
			FreeRotation = LastCameraRotation;
			bFreeInit = true;
		}
		else
		{
			FreeLocation = CameraPawn->GetActorLocation(); // moved by an origin shift
			FreeRotation = CameraPawn->GetActorRotation();
		}
		FreeRotation.Yaw += MouseX * MouseLookDegPerCount;
		FreeRotation.Pitch = FMath::Clamp(FreeRotation.Pitch + MouseY * MouseLookDegPerCount, -89.0, 89.0);
		FreeRotation.Roll = 0.0;
		FreeSpeedMps = FMath::Clamp(FreeSpeedMps * FMath::Pow(1.25, Wheel), 1.0, 2000.0);
		const double Speed = FreeSpeedMps * (bKeys && PC->IsInputKeyDown(EKeys::LeftShift) ? FreeFastFactor : 1.0) * CmPerM * Dt;
		const FRotationMatrix M(FreeRotation);
		FVector Move = FVector::ZeroVector;
		if (bKeys)
		{
			Move += M.GetUnitAxis(EAxis::X) * ((PC->IsInputKeyDown(EKeys::W) ? 1.0 : 0.0) - (PC->IsInputKeyDown(EKeys::S) ? 1.0 : 0.0));
			Move += M.GetUnitAxis(EAxis::Y) * ((PC->IsInputKeyDown(EKeys::D) ? 1.0 : 0.0) - (PC->IsInputKeyDown(EKeys::A) ? 1.0 : 0.0));
			Move += FVector::UpVector * ((PC->IsInputKeyDown(EKeys::E) ? 1.0 : 0.0) - (PC->IsInputKeyDown(EKeys::Q) ? 1.0 : 0.0));
		}
		FreeLocation += Move * Speed;
	}
}

FAzosMenuModel AAzosIGDirector::MenuModel() const
{
	FAzosMenuModel M;
	M.View = View;
	M.bSound = bAudio;
	M.Volume = Volume;
	M.bStatusText = bHud;
	M.bShowRoute = bShowRoute;
	M.bVisionCamera = bVisionCamera;
	M.bHostLive = Link.HasHost() && FPlatformTime::Seconds() - Link.GetLastMessageTime() < HostSilentS;
	M.bCrashed = bCrashed;
	M.bCollision = Host.Crash.Kind == AzosScene::CrashHit;
	// the pilot aids, while the simulator sends them
	M.bAids = M.bHostLive && Host.bHaveAids && Host.Aids.bRequests;
	M.bGuide = Host.Aids.bGuide;
	M.bAdvice = Host.Aids.bAdvice;
	M.bHelp = Host.Aids.bHelp;
	M.bModesValid = Host.Aids.bModesValid;
	M.ApModes = Host.Aids.Modes;
	for (int32 K = 0; K < 2; ++K)
	{
		const char* Word = Host.EngineState[K] != AzosScene::Unknown ? AzosScene::EngineWord(Host.EngineState[K])
																	 : AzosScene::SwitchName(Host.EngineSwitch[K]);
		M.Engines += (K > 0 ? TEXT("   ") : TEXT("")) + FString(ANSI_TO_TCHAR(Word));
	}
	if (bCrashed)
	{
		ANSICHAR Text[AzosScene::CrashTextParts * AzosScene::TextChars + 1];
		Host.Crash.Get(Text);
		M.CrashReason = ANSI_TO_TCHAR(Text);
	}
	return M;
}

void AAzosIGDirector::SetMenuOpen(bool bOpen)
{
	if (bOpen)
	{
		Menu.Open();
	}
	else
	{
		Menu.Close();
	}
	UE_LOG(LogAzosIG, Display, TEXT("Menu %s"), bOpen ? TEXT("open: the simulation pauses") : TEXT("closed"));
	MenuInputMode(bOpen);
}

void AAzosIGDirector::MenuInputMode(bool bOpen)
{
	if (APlayerController* PC = GetWorld()->GetFirstPlayerController())
	{
		// the mouse points and clicks in the menu; it looks around again when it closes
		PC->bShowMouseCursor = bOpen;
		if (bOpen)
		{
			FInputModeGameAndUI Mode;
			Mode.SetHideCursorDuringCapture(false);
			PC->SetInputMode(Mode);
		}
		else
		{
			PC->SetInputMode(FInputModeGameOnly());
		}
	}
}

void AAzosIGDirector::SetSound(bool bOn, float NewVolume)
{
	bAudio = bOn;
	Volume = FMath::Clamp(NewVolume, 0.0f, 1.0f);
	if (Ownship != nullptr)
	{
		Ownship->SetSoundEnabled(bAudio);
		Ownship->SetVolume(Volume);
	}
	if (!bAudio && Aural != nullptr)
	{
		Aural->Stop();
	}
}

void AAzosIGDirector::Request(ERequest What)
{
	if (!Link.HasHost())
	{
		UE_LOG(LogAzosIG, Display, TEXT("Request %d to the simulator (no simulator)"), static_cast<int32>(What));
		return;
	}
	if (RequestQueue.Num() < RequestQueueMax)
	{
		RequestQueue.Add(What); // sent with the IG state, one at a time (Tick)
	}
}

AzosCigi::FEvent AAzosIGDirector::IgState() const
{
	AzosCigi::FEvent E {};
	E.Id = EventState;
	E.Data[0] = (Menu.IsOpen() ? StateMenuOpen : 0u) | (bAudio ? StateSoundOn : 0u) | StateMenuAvailable |
		(IsSolid() ? StateSolid : 0u) | (bFallbackGround ? StateNoScenery : 0u) | (static_cast<uint32>(View) << StateViewShift) |
		(bDestDrawn ? StateDestDrawn : 0u) | (static_cast<uint32>(FMath::Clamp(ObstaclesDrawn, 0, 255)) << StateObstShift) |
		(bShowRoute ? StateRouteOn : 0u) | (bVisionCamera ? StateVisionCamera : 0u) |
		(static_cast<uint32>(FMath::Clamp(RouteDrawn, 0, 255)) << StateRouteShift);
	E.Data[1] = WordFromFloat(Volume);
	E.Data[2] = static_cast<uint32>(RequestSerial) | (static_cast<uint32>(RequestCode) << 16);
	return E;
}

void AAzosIGDirector::ApplyMenuAction(EAzosMenuAction Action, const FAzosMenuModel& M)
{
	switch (Action)
	{
	case EAzosMenuAction::Closed:
		SetMenuOpen(false);
		break;
	case EAzosMenuAction::ViewChanged:
		View = M.View;
		bLocalView = true;
		bFreeInit = false;
		break;
	case EAzosMenuAction::SoundChanged:
		SetSound(M.bSound, M.Volume);
		break;
	case EAzosMenuAction::StatusChanged:
		bHud = M.bStatusText;
		break;
	case EAzosMenuAction::RouteChanged:
		SetShowRoute(M.bShowRoute, TEXT("menu"));
		break;
	case EAzosMenuAction::VisionCameraChanged:
		SetVisionCamera(M.bVisionCamera, TEXT("menu"));
		break;
	case EAzosMenuAction::OpenTelemetry:
		Request(ERequest::OpenTelemetry);
		break;
	case EAzosMenuAction::OpenGroundStation:
		Request(ERequest::OpenGroundStation);
		break;
	case EAzosMenuAction::Quit:
		// the simulator resumes as before the menu (it hears the request in the next frames); then the IG goes
		Request(ERequest::Quit);
		QuitAt = FPlatformTime::Seconds() + QuitDelayS;
		break;
	case EAzosMenuAction::FlyHere:
		Request(ERequest::FlyHere);
		break;
	case EAzosMenuAction::FlyStart:
		Request(ERequest::FlyStart);
		break;
	case EAzosMenuAction::ChangeLocation:
		Request(ERequest::OpenLauncher);
		break;
	case EAzosMenuAction::EnginesUp:
		Request(ERequest::EnginesUp);
		break;
	case EAzosMenuAction::EnginesDown:
		Request(ERequest::EnginesDown);
		break;
	case EAzosMenuAction::AdviceOn:
		Request(ERequest::AdviceOn);
		break;
	case EAzosMenuAction::AdviceOff:
		Request(ERequest::AdviceOff);
		break;
	case EAzosMenuAction::ApHover:
	case EAzosMenuAction::ApAlt:
	case EAzosMenuAction::ApHdg:
	case EAzosMenuAction::ApSpd:
	case EAzosMenuAction::AutoTakeoff:
	case EAzosMenuAction::AutoLand:
	case EAzosMenuAction::ApOff:
	case EAzosMenuAction::Mission:
	case EAzosMenuAction::Help:
	{
		// the flight resumes with the mode, and the help card is read over the picture
		const ERequest What = Action == EAzosMenuAction::ApHover ? ERequest::ApHover
			: Action == EAzosMenuAction::ApAlt                  ? ERequest::ApAlt
			: Action == EAzosMenuAction::ApHdg                  ? ERequest::ApHdg
			: Action == EAzosMenuAction::ApSpd                  ? ERequest::ApSpd
			: Action == EAzosMenuAction::AutoTakeoff            ? ERequest::AutoTakeoff
			: Action == EAzosMenuAction::AutoLand               ? ERequest::AutoLand
			: Action == EAzosMenuAction::ApOff                  ? ERequest::ApOff
			: Action == EAzosMenuAction::Mission                ? ERequest::Mission
																: ERequest::Help;
		Request(What);
		SetMenuOpen(false);
		break;
	}
	default:
		break;
	}
}

void AAzosIGDirector::HandleMenu(APlayerController* PC)
{
	// The controller through the simulator: counters of presses; their first values, and those of a
	// new simulator, are not presses
	const FString HostText = Link.GetHostText();
	if (!Host.bHaveMenuInput || HostText != MenuHost)
	{
		bMenuSeen = false;
		MenuHost = HostText;
	}
	uint32 Presses[MenuKeys] = {};
	if (Host.bHaveMenuInput)
	{
		for (int32 K = 0; K < MenuKeys; ++K)
		{
			const uint32 Mask = K >= MenuLeft ? 0xFFFFu : 0xFFFFFFFFu;
			Presses[K] = bMenuSeen ? FMath::Min((Host.MenuCount[K] - SeenMenu[K]) & Mask, MenuMaxSteps) : 0u;
			SeenMenu[K] = Host.MenuCount[K];
		}
		bMenuSeen = true;
	}
	FAzosMenuModel M = MenuModel();
	Menu.Sync(M);
	auto Do = [&](EAzosMenuAction A)
	{
		if (A != EAzosMenuAction::None)
		{
			ApplyMenuAction(A, M);
			M = MenuModel();
		}
	};
	// Esc or OPTIONS: open; in the menu, back (closes it at the top)
	const uint32 Toggles = Presses[MenuToggle] + (PC->WasInputKeyJustPressed(EKeys::Escape) ? 1u : 0u);
	for (uint32 I = 0; I < Toggles; ++I)
	{
		if (!Menu.IsOpen())
		{
			SetMenuOpen(true);
		}
		else
		{
			Do(Menu.Back());
		}
	}
	if (!Menu.IsOpen())
	{
		if (bCrashed && bCrashScreen)
		{
			Menu.OpenCrash(Host.bHaveSim && Host.Sim.bHaveSimGround); // while the aircraft is crashed the crash screen is what a closed menu leaves
			MenuInputMode(true);
		}
		return;
	}
	const uint32 Ups = Presses[MenuUp] + (PC->WasInputKeyJustPressed(EKeys::Up) ? 1u : 0u);
	const uint32 Downs = Presses[MenuDown] + (PC->WasInputKeyJustPressed(EKeys::Down) ? 1u : 0u);
	const uint32 Lefts = Presses[MenuLeft] + (PC->WasInputKeyJustPressed(EKeys::Left) ? 1u : 0u);
	const uint32 Rights = Presses[MenuRight] + (PC->WasInputKeyJustPressed(EKeys::Right) ? 1u : 0u);
	const uint32 Selects = Presses[MenuSelect] + (PC->WasInputKeyJustPressed(EKeys::Enter) ? 1u : 0u) +
		(PC->WasInputKeyJustPressed(EKeys::SpaceBar) ? 1u : 0u);
	const uint32 Backs = Presses[MenuBack] + (PC->WasInputKeyJustPressed(EKeys::BackSpace) ? 1u : 0u);
	for (uint32 I = 0; I < Ups; ++I)
	{
		Menu.Up();
	}
	for (uint32 I = 0; I < Downs; ++I)
	{
		Menu.Down();
	}
	for (uint32 I = 0; I < Lefts && Menu.IsOpen(); ++I)
	{
		Do(Menu.Left(M));
	}
	for (uint32 I = 0; I < Rights && Menu.IsOpen(); ++I)
	{
		Do(Menu.Right(M));
	}
	for (uint32 I = 0; I < Selects && Menu.IsOpen(); ++I)
	{
		Do(Menu.Select(M));
	}
	for (uint32 I = 0; I < Backs && Menu.IsOpen(); ++I)
	{
		Do(Menu.Back());
	}
	float X = 0.0f;
	float Y = 0.0f;
	if (Menu.IsOpen() && PC->GetMousePosition(X, Y))
	{
		Do(Menu.Mouse(FVector2D(X, Y), PC->WasInputKeyJustPressed(EKeys::LeftMouseButton), M));
	}
}

void AAzosIGDirector::DrawMenu(UCanvas* Canvas)
{
	const FAzosMenuModel M = MenuModel();
	Menu.Sync(M);
	Menu.Draw(Canvas, M);
}

void AAzosIGDirector::UpdateAural(double Now)
{
	if (Aural == nullptr)
	{
		Aural = NewObject<UAzosAuralPlayer>(this);
	}
	const bool bHostUp = Link.HasHost() && Now - Link.GetLastMessageTime() < HostSilentS;
	if (Host.bHaveAural)
	{
		// a new alert, if the simulator gave it to this player (else the ground station says it)
		if (bAuralSeen && Host.AuralSerial != SeenAuralSerial && Host.bAuralIgPlays && bAudio && Volume > 0.0f)
		{
			UE_LOG(LogAzosIG, Display, TEXT("Aural alert: %s %s"), Host.AuralKind == EAural::Warning ? TEXT("warning") : TEXT("caution"), *Host.AuralText);
			Aural->Play(Host.AuralKind, Host.AuralText);
		}
		SeenAuralSerial = Host.AuralSerial;
		bAuralSeen = true;
	}
	if (!bHostUp)
	{
		bAuralSeen = false;
		Host.bHaveAural = false;
	}
	const int32 Port = DisplaySettings.Port > 0 ? DisplaySettings.Port : Host.HttpPort;
	Aural->Tick(GetWorld(), Now, bHostUp ? Link.GetHostIp() : FString(), bHostUp && bAudio ? Port : 0, Volume);
}

void AAzosIGDirector::UpdateMonitor()
{
	if (Monitor <= 0 || MonitorStep > 2 || GEngine == nullptr || GEngine->GameViewport == nullptr || !FSlateApplication::IsInitialized())
	{
		return;
	}
	const TSharedPtr<SWindow> Window = GEngine->GameViewport->GetWindow();
	if (!Window.IsValid())
	{
		return;
	}
	// numbered as the AZOS app numbers them (its "ig start" passes the same number)
	const TArray<FAzosMonitorEntry> List = ListAzosMonitors();
	if (MonitorStep == 0)
	{
		for (int32 I = 0; I < List.Num(); ++I)
		{
			const FPlatformRect& R = List[I].Rect;
			UE_LOG(LogAzosIG, Display, TEXT("Monitor %d: %d x %d at %d, %d%s"), I + 1, R.Right - R.Left, R.Bottom - R.Top, R.Left, R.Top,
				List[I].bPrimary ? TEXT(" (primary)") : TEXT(""));
		}
		if (Monitor > List.Num())
		{
			UE_LOG(LogAzosIG, Warning, TEXT("-AzosMonitor=%d: there are %d monitors; the window stays where it is"), Monitor, List.Num());
			MonitorStep = 3;
			return;
		}
	}
	const FPlatformRect& R = List[Monitor - 1].Rect;
	if (MonitorStep == 0)
	{
		// windowed on that monitor first: borderless full screen takes the monitor the window is on
		Window->SetWindowMode(EWindowMode::Windowed);
		Window->MoveWindowTo(FVector2D(R.Left + (R.Right - R.Left) / 4, R.Top + (R.Bottom - R.Top) / 4));
		MonitorStep = 1;
	}
	else if (MonitorStep == 1)
	{
		FSystemResolution::RequestResolutionChange(R.Right - R.Left, R.Bottom - R.Top, EWindowMode::WindowedFullscreen);
		MonitorStep = 2;
	}
	else
	{
		const FVector2D At = Window->GetPositionInScreen();
		UE_LOG(LogAzosIG, Display, TEXT("Monitor %d: borderless full screen, %d x %d (window at %.0f, %.0f)"), Monitor, R.Right - R.Left, R.Bottom - R.Top, At.X, At.Y);
		MonitorStep = 3;
	}
}

void AAzosIGDirector::GuardOwnship()
{
	OwnRaiseM = 0.0;
	if (Ownship == nullptr || Georeference == nullptr || Ownship->IsHidden() || Tileset == nullptr)
	{
		return;
	}
	const FVector P = Ownship->GetLonLatMsl();
	double Ground = 0.0;
	if (!TraceGround(P.Y, P.X, Ground))
	{
		++StatsNoGround;
		return;
	}
	// the skids' lowest point: the host's position is the model's origin (docs/icd/cigi-ig.md)
	const double Skids = P.Z + Geoid() + SkidHeightM;
	const double Into = Ground - Skids;
	if (!bCover && Host.SimState == ESimState::Running)
	{
		StatsMinClearM = FMath::Min(StatsMinClearM, -Into);
	}
	const bool bFliesOnThis = Host.bHaveSim && Host.Sim.bHaveSimGround;
	if (Into > 0.0 && (bFliesOnThis || Into <= OwnRaiseMaxM))
	{
		const FVector At = Ownship->GetActorLocation();
		const FVector Up = Georeference->ComputeEastSouthUpToUnrealTransformation(At).TransformVector(FVector(0, 0, 1)).GetSafeNormal();
		Ownship->SetActorLocation(At + Up * Into * CmPerM);
		OwnRaiseM = Into;
	}
	if (!bCover)
	{
		StatsMinDrawnM = FMath::Min(StatsMinDrawnM, OwnRaiseM - Into);
	}
}

FVector AAzosIGDirector::KeepOutOfObstacles(const FVector* Pivot, const FVector& Want) const
{
	FVector At = Want;
	for (const AAzosObstacle* O : Obstacles)
	{
		if (!IsValid(O) || O->IsHidden())
		{
			continue;
		}
		double B[3];
		O->ToLocal(At, B);
		if (Pivot != nullptr)
		{
			double A[3];
			O->ToLocal(*Pivot, A);
			if (AzosScene::InsideObstacle(O->Drawn(), A, 0.0))
			{
				continue; // the aircraft is in it (it hit it): the view stays as it is
			}
			const double T = AzosScene::SegmentEntry(O->Drawn(), A, B, CameraRadiusM);
			if (T >= 0.0 && T < 1.0)
			{
				At = *Pivot + (At - *Pivot) * T; // where the camera's sphere would touch it
			}
		}
		else if (AzosScene::InsideObstacle(O->Drawn(), B, CameraRadiusM))
		{
			B[2] = O->Drawn().HeightM + CameraRadiusM + CameraClearM; // over its top
			At = O->FromLocal(B);
		}
	}
	return At;
}

FVector AAzosIGDirector::GuardCamera(const FVector* Pivot, const FVector& WantIn, const FVector& Up) const
{
	const FVector Want = KeepOutOfObstacles(Pivot, WantIn);
	if (Tileset == nullptr || WorldKind != EWorldKind::Cesium)
	{
		return Want;
	}
	FCollisionQueryParams Query(SCENE_QUERY_STAT(AzosCamera), false);
	Query.AddIgnoredActor(this);
	if (Ownship != nullptr)
	{
		Query.AddIgnoredActor(Ownship);
	}
	FVector At = Want;
	FHitResult Hit;
	if (Pivot != nullptr &&
		GetWorld()->SweepSingleByChannel(Hit, *Pivot, Want, FQuat::Identity, ECC_Visibility, FCollisionShape::MakeSphere(CameraRadiusM * CmPerM), Query))
	{
		At = Hit.Location; // the sphere's centre where it touched
	}
	const FVector Top = At + Up * CameraProbeM * CmPerM;
	const FVector Bottom = At - Up * CameraProbeM * CmPerM;
	if (GetWorld()->LineTraceSingleByChannel(Hit, Top, Bottom, ECC_Visibility, Query))
	{
		const double Height = FVector::DotProduct(At - Hit.ImpactPoint, Up) / CmPerM;
		if (Height < CameraClearM)
		{
			At += Up * (CameraClearM - Height) * CmPerM;
		}
	}
	return At;
}

float AAzosIGDirector::TilesLoadedPct() const
{
	float Pct = 100.0f;
	for (const ACesium3DTileset* T : { Tileset, Buildings })
	{
		if (T != nullptr)
		{
			Pct = FMath::Min(Pct, T->GetLoadProgress());
		}
	}
	return Pct;
}

void AAzosIGDirector::UpdateScreenshots(double Now)
{
	if (ShotDir.IsEmpty())
	{
		return;
	}
	if (ShotEveryS <= 0.0)
	{
		// On request: a test driver writes <ShotDir>/request.txt holding a picture name; the view
		// stays the host's (or the keyboard's).
		if (Now < NextShot)
		{
			return;
		}
		NextShot = Now + ShotPollS;
		if (PendingShot.IsEmpty())
		{
			const FString Request = FPaths::Combine(ShotDir, ShotRequestFile);
			FString Name;
			if (!FPaths::FileExists(Request) || !FFileHelper::LoadFileToString(Name, *Request))
			{
				return;
			}
			IFileManager::Get().Delete(*Request, false, true, true);
			Name.TrimStartAndEndInline();
			if (Name.StartsWith(TEXT("hole ")))
			{
				// a test of the scenery that failed to load: for so many seconds no terrain is found
				// (docs/icd/cigi-ig.md, "Where the scenery has not loaded")
				const double Seconds = FMath::Clamp(FCString::Atod(*Name.Mid(5)), 0.0, 600.0);
				TestHoleUntil = Now + Seconds;
				UE_LOG(LogAzosIG, Display, TEXT("Test: no terrain is found for %.0f s (as where tiles failed to load)"), Seconds);
				return;
			}
			Name = FPaths::MakeValidFileName(Name.TrimStartAndEnd(), TEXT('_'));
			PendingShot = Name.IsEmpty() ? FString::Printf(TEXT("ig_%02d"), ShotCount) : Name;
			PendingShotSince = Now;
			PendingShotRequests = FAzosTileBudget::GetRunRequests();
			PendingShotGoogle = FAzosTileBudget::GetRunGoogleRequests();
			if (bFrozenView)
			{
				SetTilesFrozen(false); // load this view's tiles
			}
		}
		// Let the tiles in view finish loading (or give up after ShotSettleMaxS).
		const double Waited = Now - PendingShotSince;
		const float Loaded = TilesLoadedPct();
		if (Waited < ShotSettleMinS || (Loaded < 100.0f && Waited < ShotSettleMaxS))
		{
			return;
		}
		const FString File = FPaths::Combine(ShotDir, PendingShot + TEXT(".png"));
		FScreenshotRequest::RequestScreenshot(File, true, false);
		UE_LOG(LogAzosIG, Display, TEXT("Screenshot %s (tiles %.0f %% loaded after %.1f s; HTTP requests for it %lld, Google %lld; Google this run %lld)"),
			*File, Loaded, Waited, FAzosTileBudget::GetRunRequests() - PendingShotRequests, FAzosTileBudget::GetRunGoogleRequests() - PendingShotGoogle,
			FAzosTileBudget::GetRunGoogleRequests());
		PendingShot.Reset();
		++ShotCount;
		if (bFrozenView)
		{
			SetTilesFrozen(true); // the drawn tiles stay; nothing new loads until the next request
		}
		return;
	}
	if (ShotSwitchAt > 0.0 && Now >= ShotSwitchAt)
	{
		ShotSwitchAt = 0.0;
		View = static_cast<EView>(ShotCount % static_cast<int32>(EView::Count));
		bLocalView = true;
		bFreeInit = false;
	}
	if (Now < NextShot)
	{
		return;
	}
	// A request is served when the next frame is drawn: the view changes a second later.
	const FString File = FPaths::Combine(ShotDir, FString::Printf(TEXT("ig_%02d_%s.png"), ShotCount, ViewName(View)));
	FScreenshotRequest::RequestScreenshot(File, true, false);
	UE_LOG(LogAzosIG, Display, TEXT("Screenshot %s"), *File);
	++ShotCount;
	ShotSwitchAt = Now + ShotSwitchS;
	NextShot = Now + FMath::Max(ShotEveryS, ShotMinEveryS);
}

void AAzosIGDirector::SetGlance(bool bOn, const TCHAR* Why)
{
	if (bOn != bGlance)
	{
		bGlance = bOn;
		UE_LOG(LogAzosIG, Display, TEXT("Cockpit view: %s (%s)"), bOn ? TEXT("glance at the panel") : TEXT("back to the resting look"), Why);
	}
}

void AAzosIGDirector::UpdateCamera(float Dt)
{
	if (View != EView::Cockpit)
	{
		bGlance = false;
		GlanceK = 0.0f;
		GlanceKeyAt = -1.0;
	}
	if (CameraPawn == nullptr)
	{
		CameraPawn = Cast<AAzosCameraPawn>(GetWorld()->GetFirstPlayerController() != nullptr ? GetWorld()->GetFirstPlayerController()->GetPawn() : nullptr);
	}
	if (CameraPawn == nullptr || Ownship == nullptr || Georeference == nullptr)
	{
		return;
	}
	const FTransform Own = Ownship->GetActorTransform();
	const FVector OwnAt = Own.GetLocation();
	const FMatrix Esu = Georeference->ComputeEastSouthUpToUnrealTransformation(OwnAt);
	const FVector East = Esu.TransformVector(FVector(1, 0, 0)).GetSafeNormal();
	const FVector North = -Esu.TransformVector(FVector(0, 1, 0)).GetSafeNormal();
	const FVector Up = Esu.TransformVector(FVector(0, 0, 1)).GetSafeNormal();
	const double Heading = Ownship->GetTrueHeadingDeg();
	auto Horizontal = [&](double DegFromNorth)
	{
		const double R = FMath::DegreesToRadians(DegFromNorth);
		return North * FMath::Cos(R) + East * FMath::Sin(R);
	};
	FVector Location = LastCameraLocation;
	FRotator Rotation = LastCameraRotation;
	float Fov = DefaultFovDeg;
	// the controller's look (R1 held + right stick, through the host), degrees this frame
	const float LookRate = Host.bLook ? Host.LookRateDegS * Dt : 0.0f;
	const float LookYawStep = Host.LookX * LookRate;
	const float LookPitchStep = Host.LookY * LookRate;
	const FVector Pivot = OwnAt + Up * CmPerM;
	switch (View)
	{
	case EView::Cockpit:
	{
		// the resting look: the host's View Control angles and horizontal FOV; then the head look
		const float RestYaw = Host.bHaveViewCtrl ? Host.ViewCtrl.Yaw : 0.0f;
		const float RestPitch = Host.bHaveViewCtrl ? Host.ViewCtrl.Pitch : 0.0f;
		const float HostFov = Host.bHaveViewDef ? (Host.ViewDef.Right - Host.ViewDef.Left) : 90.0f;
		if (MouseX != 0.0f || MouseY != 0.0f || Wheel != 0.0f)
		{
			// looking around or zooming during a glance: the head takes the view where it is
			if (GlanceK > 0.0f && HostFov > 0.0f)
			{
				HeadYaw = LookYaw - RestYaw;
				HeadPitch = LookPitch - RestPitch;
				CockpitZoom = LookFov / HostFov;
			}
			if (bGlance)
			{
				SetGlance(false, TEXT("mouse"));
			}
			GlanceK = 0.0f;
		}
		if (LookRate != 0.0f && (LookYawStep != 0.0f || LookPitchStep != 0.0f))
		{
			if (bGlance)
			{
				SetGlance(false, TEXT("controller look"));
			}
			GlanceK = 0.0f;
		}
		HeadYaw = FMath::Clamp(HeadYaw + MouseX * MouseLookDegPerCount + LookYawStep, -160.0f, 160.0f);
		HeadPitch = FMath::Clamp(HeadPitch + MouseY * MouseLookDegPerCount + LookPitchStep, -80.0f, 60.0f);
		CockpitZoom = FMath::Clamp(CockpitZoom * FMath::Pow(0.9f, Wheel), 0.2f, 1.5f);
		// the glance eases (smoothstep over the host's time) from the head look to the panel look
		GlanceK = Host.bHaveGlance ? FMath::Clamp(GlanceK + (bGlance ? Dt : -Dt) / FMath::Max(Host.GlanceTimeS, SmallestGlanceTimeS), 0.0f, 1.0f) : 0.0f;
		const float S = GlanceK * GlanceK * (3.0f - 2.0f * GlanceK);
		const float HeadLookYaw = RestYaw + HeadYaw;
		const float HeadLookPitch = RestPitch + HeadPitch;
		const float HeadLookFov = FMath::Clamp(HostFov * CockpitZoom, 5.0f, 170.0f);
		LookYaw = HeadLookYaw + (Host.GlanceYawDeg - HeadLookYaw) * S;
		LookPitch = HeadLookPitch + (Host.GlancePitchDeg - HeadLookPitch) * S;
		LookFov = HeadLookFov + (Host.GlanceFovDeg - HeadLookFov) * S;
		Location = Own.TransformPosition(Ownship->GetEyeLocal());
		Rotation = (Own.GetRotation() * FRotator(LookPitch, LookYaw, 0.0f).Quaternion()).Rotator();
		Fov = FMath::Clamp(LookFov, 5.0f, 170.0f);
		break;
	}
	case EView::Chase:
	{
		if (!bChaseInit)
		{
			ChaseHeading = Heading;
			bChaseInit = true;
		}
		ChaseHeading += WrapDeg180(Heading - ChaseHeading) * (1.0 - FMath::Exp(-Dt / ChaseLagS));
		ChaseDistanceM = FMath::Clamp(ChaseDistanceM * FMath::Pow(0.9, Wheel), 8.0, 200.0);
		// the controller's look turns the camera around the aircraft; released, it swings back behind
		if (Host.bLook)
		{
			ChaseLookYaw = static_cast<float>(WrapDeg180(ChaseLookYaw + LookYawStep));
			ChaseLookPitch += LookPitchStep;
		}
		else
		{
			const float Back = FMath::Exp(-Dt / ChaseLookBackS);
			ChaseLookYaw *= Back;
			ChaseLookPitch *= Back;
		}
		const double Rest = FMath::RadiansToDegrees(FMath::Atan(ChaseHeightRatio));
		ChaseLookPitch = static_cast<float>(FMath::Clamp(Rest + ChaseLookPitch, LookPitchMinDeg, LookPitchMaxDeg) - Rest);
		const double E = FMath::DegreesToRadians(Rest + ChaseLookPitch);
		const double Reach = ChaseDistanceM * FMath::Sqrt(1.0 + ChaseHeightRatio * ChaseHeightRatio) * CmPerM;
		Location = OwnAt + (Horizontal(ChaseHeading + 180.0 + ChaseLookYaw) * FMath::Cos(E) + Up * FMath::Sin(E)) * Reach;
		Location = GuardCamera(&Pivot, Location, Up);
		LookRotation(Location, OwnAt + Up * CmPerM, Up, Rotation);
		break;
	}
	case EView::Orbit:
	{
		if (FMath::Abs(MouseX) + FMath::Abs(MouseY) > 0.0f || (Host.bLook && LookRate != 0.0f))
		{
			OrbitYaw += MouseX * OrbitDegPerCount + LookYawStep;
			OrbitPitch = FMath::Clamp(OrbitPitch - MouseY * OrbitDegPerCount + LookPitchStep, static_cast<double>(LookPitchMinDeg), static_cast<double>(LookPitchMaxDeg));
			OrbitIdle = 0.0;
		}
		else
		{
			OrbitIdle += Dt;
			if (OrbitIdle > OrbitIdleS)
			{
				OrbitYaw += OrbitAutoDegS * Dt;
			}
		}
		OrbitDistanceM = FMath::Clamp(OrbitDistanceM * FMath::Pow(0.9, Wheel), 8.0, 500.0);
		const double P = FMath::DegreesToRadians(OrbitPitch);
		const FVector Dir = Horizontal(Heading + OrbitYaw) * FMath::Cos(P) + Up * FMath::Sin(P);
		Location = GuardCamera(&Pivot, OwnAt + Dir * OrbitDistanceM * CmPerM, Up);
		LookRotation(Location, OwnAt, Up, Rotation);
		break;
	}
	case EView::Tower:
	{
		if (Host.bHaveViewMode && (Host.TowerLat != 0.0 || Host.TowerLon != 0.0))
		{
			Location = Georeference->TransformLongitudeLatitudeHeightPositionToUnreal(FVector(Host.TowerLon, Host.TowerLat, Host.TowerMslM + Geoid()));
		}
		else
		{
			Location = OwnAt + (Horizontal(225.0) * 250.0 + Up * 25.0) * CmPerM;
		}
		Location = GuardCamera(nullptr, Location, Up);
		LookRotation(Location, OwnAt, Up, Rotation);
		const double DistM = FMath::Max((OwnAt - Location).Size() / CmPerM, 1.0);
		TowerZoom = FMath::Clamp(TowerZoom * FMath::Pow(0.9, Wheel), 0.1, 10.0);
		Fov = static_cast<float>(FMath::Clamp(FMath::RadiansToDegrees(2.0 * FMath::Atan(TowerSpanM * TowerZoom / DistM)), 1.0, 90.0));
		break;
	}
	case EView::Free:
	default:
		FreeLocation = GuardCamera(nullptr, FreeLocation, Up);
		Location = FreeLocation;
		Rotation = FreeRotation;
		break;
	}
	LastCameraLocation = Location;
	LastCameraRotation = Rotation;
	LastCameraFov = Fov;
	ApplyJolt(FPlatformTime::Seconds(), Location, Rotation); // a crash shakes the picture, not the camera's place
	CameraPawn->SetView(Location, Rotation, Fov);
	Ownship->SetCockpitView(View == EView::Cockpit);
	Ownship->SetViewer(Location);
	if (Environment != nullptr)
	{
		Environment->UpdateCamera(Location, Dt);
	}
}

void AAzosIGDirector::GetStatusLines(TArray<FString>& Out) const
{
	if (!bHud)
	{
		return;
	}
	const double Now = FPlatformTime::Seconds();
	const bool bHostLive = Link.HasHost() && (Now - Link.GetLastMessageTime()) < HostSilentS;
	if (!Link.IsOpen())
	{
		Out.Add(FString::Printf(TEXT("AZOS IG | CIGI 3.3 | UDP port %d could not be opened (see the log)"), CigiPort));
	}
	else if (!bHostLive)
	{
		Out.Add(FString::Printf(TEXT("AZOS IG | CIGI 3.3 on UDP %d | waiting for the host: azos_sitl --ig <this computer>:%d | IG %.0f fps"),
			Link.GetPort(), Link.GetPort(), FrameRate));
	}
	else
	{
		Out.Add(FString::Printf(TEXT("AZOS IG | CIGI 3.3 on UDP %d | host %s | %.0f Hz in | IG %.0f fps | host frame %u | errors %u"),
			Link.GetPort(), *Link.GetHostText(), Link.GetHostRate(), FrameRate, Link.GetLastHostFrame(), Link.GetErrorCount()));
		// the same port, PID and SIM T as the ground station's top bar
		Out.Add(FString::Printf(TEXT("simulator: web port %d | PID %u | sim time %.1f s"), Host.HttpPort, Host.SimPid,
			Host.Timestamp * 1.0e-5));
	}
	if (Ownship != nullptr && Host.bHaveEntity)
	{
		const FVector P = Ownship->GetLonLatMsl();
		const TCHAR* State = Host.SimState == ESimState::Paused ? TEXT("paused") : (Host.SimState == ESimState::Crashed ? TEXT("crashed") : TEXT("running"));
		Out.Add(FString::Printf(TEXT("ownship %.6f %s %.6f %s | %.1f m MSL | heading %03.0f | Nr %.0f %% | simulation %s | view %s (%s)"),
			FMath::Abs(P.Y), P.Y >= 0 ? TEXT("N") : TEXT("S"), FMath::Abs(P.X), P.X >= 0 ? TEXT("E") : TEXT("W"), P.Z,
			Ownship->GetTrueHeadingDeg(), Ownship->GetRotorNrPct(), State, ViewName(View), bLocalView ? TEXT("local") : TEXT("host")));
	}
	FString World;
	if (Tileset != nullptr && WorldKind == EWorldKind::Cesium)
	{
		World = FString::Printf(TEXT("Cesium ion World Terrain + %s + %s (token from %s)"), bImageryFallback ? TEXT("Sentinel-2") : TEXT("Bing Maps Aerial"),
			Buildings != nullptr ? TEXT("OSM Buildings") : TEXT("no buildings"), *TokenSource);
	}
	else if (Tileset != nullptr)
	{
		World = FString::Printf(TEXT("Google Photorealistic 3D Tiles (key from %s)"), *KeySource);
	}
	else if (bGoogleCapped && !bWorldDropped)
	{
		World = TEXT("flat ground (Google 3D Tiles off: cap)");
	}
	else
	{
		World = FString::Printf(TEXT("flat ground (%s)"), FlatReason.IsEmpty() ? TEXT("no world") : *FlatReason);
	}
	const FString Datum = Host.bGeoidKnown ? FString::Printf(TEXT("geoid %.1f m (host)"), Host.GeoidM)
		: (Tileset == nullptr ? FString(TEXT("MSL = ellipsoid")) : (bDatumKnown ? FString::Printf(TEXT("geoid %.1f m (fitted at the origin)"), DatumM) : FString(TEXT("fitting the datum ..."))));
	const FString Ground = bOwnGroundValid ? FString::Printf(TEXT("terrain below %.1f m MSL"), OwnGroundEllipsoidM - Geoid()) : FString(TEXT("terrain below: -"));
	Out.Add(FString::Printf(TEXT("world: %s | %s | %s"), *World, *Datum, *Ground));
	if (Environment != nullptr)
	{
		Out.Add(Environment->Describe());
	}
	Out.Add(FString::Printf(TEXT("ground: HOT %lld traced, %lld from the tiles | ownship drawn %.2f m up%s"), HotTraced, HotSampled, OwnRaiseM,
		bFallbackGround ? TEXT(" | no terrain here: flat ground at the simulator's height") : TEXT("")));
	Out.Add(FString::Printf(TEXT("solid scenery: %s | hull %d segments%s | contacts reported %lld | start check %u: %s"),
		IsSolid() ? TEXT("on") : TEXT("off"), Host.HullCount, Host.bHaveEntity && Host.Entity.Collision ? TEXT("") : TEXT(" (not asked for)"),
		ContactsReported, CheckSerialSeen, bChecking ? TEXT("checking") : (Spot.Result == AzosScene::ESpotResult::Clear ? TEXT("clear")
			: (Spot.Result == AzosScene::ESpotResult::Move ? TEXT("moved") : (Spot.Result == AzosScene::ESpotResult::Checking ? TEXT("-") : TEXT("not clear"))))));
	Out.Add(TEXT("1 cockpit  2 chase  3 orbit  4 tower  5 free  0 host's view | mouse look | wheel zoom | WASD QE fly (Shift fast) | P glance at the panel | C centre | M acknowledge | I vision camera | H hide | Esc menu"));
}

void AAzosIGDirector::UpdateObstacles(double Now)
{
	// the set component comes at 10 Hz: without it (an older simulator, or none) nothing is drawn
	const bool bLive = Host.bHaveObstSet && Now - Host.ObstSetTime < ObstacleSetTimeoutS && Georeference != nullptr && GetWorld() != nullptr;
	const int32 Count = bLive ? FMath::Min(static_cast<int32>(Host.ObstSet.Count), AzosScene::MaxObstacles) : 0;
	if (Obstacles.Num() != AzosScene::MaxObstacles)
	{
		Obstacles.SetNum(AzosScene::MaxObstacles);
	}
	auto Spawn = [this]() -> AAzosObstacle*
	{
		FActorSpawnParameters P;
		P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
		return GetWorld()->SpawnActor<AAzosObstacle>(AAzosObstacle::StaticClass(), FTransform::Identity, P);
	};
	ObstaclesDrawn = 0;
	for (int32 K = 0; K < AzosScene::MaxObstacles; K++)
	{
		const FAzosHostState::FObstacleSlot& Slot = Host.Obstacles[K];
		AAzosObstacle*& A = Obstacles[K];
		if (K >= Count || !Slot.bActive || !Slot.bHaveShape || !Slot.Shape.bValid)
		{
			if (IsValid(A) && !A->IsHidden())
			{
				A->SetActorHiddenInGame(true);
			}
			continue;
		}
		if (!IsValid(A))
		{
			A = Spawn();
			if (A == nullptr)
			{
				continue;
			}
		}
		const AzosScene::FObstacleShape& Sh = Slot.Shape;
		const double BottomEll = Slot.Entity.Alt + Geoid();
		const bool bChanged = A->IsHidden() || A->Lat != Slot.Entity.Lat || A->Lon != Slot.Entity.Lon ||
			FMath::Abs(A->BottomEllM - BottomEll) > 0.01 || A->YawDeg != Slot.Entity.Yaw || A->Shape.Shape != Sh.Shape ||
			A->Shape.HalfLengthM != Sh.HalfLengthM || A->Shape.HalfWidthM != Sh.HalfWidthM || A->Shape.HeightM != Sh.HeightM ||
			A->Shape.bGrounded != Sh.bGrounded;
		double Below = bChanged ? 0.0 : A->BelowM;
		if (bChanged)
		{
			A->bGroundFound = false;
			A->NextGroundCheck = Now;
		}
		if (Sh.bGrounded && Now >= A->NextGroundCheck)
		{
			// down to the IG's terrain under it, traced again now and then as the tiles get finer
			double GroundEll = 0.0;
			if (TraceGround(Slot.Entity.Lat, Slot.Entity.Lon, GroundEll))
			{
				Below = FMath::Clamp(BottomEll - GroundEll, 0.0, ObstacleMaxBelowM);
				A->bGroundFound = true;
				A->NextGroundCheck = Now + ObstacleGroundEveryS;
			}
			else
			{
				A->NextGroundCheck = Now + ObstacleGroundRetryS;
			}
		}
		if (bChanged || FMath::Abs(Below - A->BelowM) > 0.05)
		{
			A->Set(Slot.Entity.Lat, Slot.Entity.Lon, BottomEll, Slot.Entity.Yaw, Sh, Below);
			A->SetActorHiddenInGame(false);
			UE_LOG(LogAzosIG, Verbose, TEXT("Obstacle %u (slot %d): shape %d, %.1f x %.1f m, %.1f m high, %.1f m drawn below its bottom"),
				static_cast<uint32>(Sh.Number), K, static_cast<int32>(Sh.Shape), 2.0 * Sh.HalfLengthM, 2.0 * Sh.HalfWidthM, Sh.HeightM, Below);
		}
		// red while the flight computers' proximity alert names it, or when it was hit
		A->SetAlert(Sh.Number != 0 && (Host.ObstSet.Proximity == Sh.Number || Host.ObstSet.Hit == Sh.Number));
		ObstaclesDrawn++;
	}
	// the mission destination: a marker on the IG's terrain
	const bool bDest = bLive && Host.ObstSet.bDestination && Host.bHaveDest;
	if (!bDest)
	{
		if (IsValid(DestMarker) && !DestMarker->IsHidden())
		{
			DestMarker->SetActorHiddenInGame(true);
		}
		bDestDrawn = false;
		return;
	}
	if (!IsValid(DestMarker))
	{
		DestMarker = Spawn();
		if (DestMarker == nullptr)
		{
			return;
		}
	}
	const bool bMoved = DestMarker->IsHidden() || DestMarker->Lat != Host.Dest.Lat || DestMarker->Lon != Host.Dest.Lon;
	if (bMoved || Now >= DestNextGroundCheck)
	{
		double GroundEll = Host.Dest.Alt + Geoid(); // the simulator's ground, until the IG's is traced
		const bool bTraced = TraceGround(Host.Dest.Lat, Host.Dest.Lon, GroundEll);
		DestNextGroundCheck = Now + (bTraced ? ObstacleGroundEveryS : ObstacleGroundRetryS);
		if (bMoved || FMath::Abs(GroundEll - DestMarker->BottomEllM) > 0.05)
		{
			DestMarker->SetMarker(Host.Dest.Lat, Host.Dest.Lon, GroundEll);
			DestMarker->SetActorHiddenInGame(false);
		}
	}
	bDestDrawn = true;
}
