// The image generator's main loop. See AzosIGDirector.h and docs/icd/cigi-ig.md.
#include "AzosIGDirector.h"

#include "AzosAssets.h"
#include "AzosCameraPawn.h"
#include "AzosEnvironment.h"
#include "AzosHelicopter.h"
#include "AzosIG.h"
#include "Cesium3DTileset.h"
#include "Cesium3DTilesetLoadFailureDetails.h"
#include "CesiumGeoreference.h"
#include "CesiumGlobeAnchorComponent.h"
#include "CesiumSampleHeightResult.h"
#include "Components/StaticMeshComponent.h"
#include "Dom/JsonObject.h"
#include "Engine/World.h"
#include "GameFramework/PlayerController.h"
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

#include <limits>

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
	const TCHAR* const DefaultTilesetUrl = TEXT("https://tile.googleapis.com/v1/3dtiles/root.json");
	constexpr int32 KeyMinChars = 20;
	constexpr int32 KeyMaxChars = 128;
	constexpr double DatumRetryS = 5.0;
	constexpr double FlatGroundSizeM = 40000.0;   // flat ground without tiles: 40 km square under the ownship
	constexpr double EnginePlaneSizeM = 1.0;      // /Engine/BasicShapes/Plane is 1 m square
	constexpr double HostSilentS = 1.0;
	constexpr float FrameRateSmoothing = 0.05f;
	constexpr float MouseLookDegPerCount = 0.15f;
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
	constexpr double StatsEveryS = 10.0;          // frame-rate line in the log
	constexpr double ShotSwitchS = 1.0;           // next view this long after a picture is requested
	constexpr double ShotMinEveryS = 2.0;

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
	if (GConfig != nullptr)
	{
		GConfig->GetInt(SettingsSection, TEXT("CigiPort"), CigiPort, GGameIni);
		GConfig->GetString(SettingsSection, TEXT("TilesetUrl"), TilesetUrl, GGameIni);
		GConfig->GetDouble(SettingsSection, TEXT("MaximumScreenSpaceError"), ScreenSpaceError, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("GoogleKeyInUrl"), bKeyInUrl, GGameIni);
		GConfig->GetBool(SettingsSection, TEXT("ProceduralAudio"), bAudio, GGameIni);
	}
	FParse::Value(FCommandLine::Get(), TEXT("CigiPort="), CigiPort);
	if (FParse::Param(FCommandLine::Get(), TEXT("NoAudio")))
	{
		bAudio = false;
	}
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

bool AAzosIGDirector::ReadGoogleKey(FString& Key)
{
	auto Valid = [](const FString& K)
	{
		if (K.Len() < KeyMinChars || K.Len() > KeyMaxChars)
		{
			return false;
		}
		for (const TCHAR C : K)
		{
			if (!FChar::IsAlnum(C) && C != TEXT('-') && C != TEXT('_'))
			{
				return false;
			}
		}
		return true;
	};
	const FString FromEnv = FPlatformMisc::GetEnvironmentVariable(KeyEnvironmentVariable);
	if (!FromEnv.IsEmpty())
	{
		if (Valid(FromEnv))
		{
			Key = FromEnv;
			KeySource = FString::Printf(TEXT("environment variable %s"), KeyEnvironmentVariable);
			return true;
		}
		UE_LOG(LogAzosIG, Warning, TEXT("%s is set but does not look like a Map Tiles API key (ignored)"), KeyEnvironmentVariable);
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
		if (!FJsonSerializer::Deserialize(Reader, Json) || !Json.IsValid() || !Json->TryGetStringField(KeyField, FromFile))
		{
			UE_LOG(LogAzosIG, Warning, TEXT("%s has no \"%s\" string (JSON)"), *FPaths::GetCleanFilename(File), KeyField);
			continue;
		}
		if (!Valid(FromFile))
		{
			UE_LOG(LogAzosIG, Warning, TEXT("%s: \"%s\" does not look like a Map Tiles API key (ignored)"), *FPaths::GetCleanFilename(File), KeyField);
			continue;
		}
		Key = FromFile;
		KeySource = FPaths::GetCleanFilename(File);
		return true;
	}
	KeySource = TEXT("none");
	return false;
}

void AAzosIGDirector::BeginPlay()
{
	Super::BeginPlay();
	LoadSettings();
	FString Key;
	bHaveKey = ReadGoogleKey(Key);
	UE_LOG(LogAzosIG, Display, TEXT("Google Map Tiles key: %s"), bHaveKey ? *FString::Printf(TEXT("from %s"), *KeySource) : TEXT("none (flat ground)"));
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
		}
	}
	SetupWorld((bHaveKey && !bGoogleCapped) ? Key : FString());
	Key.Reset();
	if (!Link.Open(CigiPort))
	{
		UE_LOG(LogAzosIG, Error, TEXT("The IG cannot receive the host's frames; start it with -CigiPort=<free port>"));
	}
}

void AAzosIGDirector::EndPlay(const EEndPlayReason::Type Reason)
{
	Link.Close();
	OnCesium3DTilesetLoadFailure.RemoveAll(this);
	Budget.Stop();
	Super::EndPlay(Reason);
}

void AAzosIGDirector::SetupWorld(const FString& Key)
{
	UWorld* World = GetWorld();
	Georeference = ACesiumGeoreference::GetDefaultGeoreference(this);
	if (!Key.IsEmpty())
	{
		CreateTileset(Key);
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
	}
	ApplyOrigin();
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
		Tileset->SetMaximumScreenSpaceError(ScreenSpaceError);
		Tileset->SetCreatePhysicsMeshes(false);
		Tileset->ShowCreditsOnScreen = true; // Google's attribution
		OnCesium3DTilesetLoadFailure.RemoveAll(this);
		OnCesium3DTilesetLoadFailure.AddUObject(this, &AAzosIGDirector::OnTilesetLoadFailure);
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
	OnCesium3DTilesetLoadFailure.RemoveAll(this);
	if (Tileset != nullptr)
	{
		Tileset->Destroy();
		Tileset = nullptr;
	}
	// The tiles' answers will not come: start the height queries and the datum afresh.
	HotSlots.Reset();
	bOwnGroundValid = false;
	bDatumInFlight = false;
	EnableFlatGround();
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
	else if (Tileset == nullptr && bGoogleCapped && !Budget.IsExhausted())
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

FString AAzosIGDirector::GetTileBudgetLine() const
{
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
	if (!bTilesFailed)
	{
		// The message is not logged: it may contain a request URL.
		UE_LOG(LogAzosIG, Error, TEXT("Google Photorealistic 3D Tiles failed to load (HTTP %d): check the key, that the Map Tiles API is enabled for it, and billing"),
			static_cast<int32>(Details.HttpStatusCode));
	}
	bTilesFailed = true;
}

void AAzosIGDirector::ServiceHot(const TArray<AzosCigi::FHotReq>& Requests)
{
	for (const AzosCigi::FHotReq& R : Requests)
	{
		FHotSlot& Slot = HotSlots.FindOrAdd(R.Id);
		Slot.Lat = R.Lat;
		Slot.Lon = R.Lon;
		Slot.Alt = R.Alt;
		Slot.Type = R.Type;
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
		if (!Slot.bInFlight)
		{
			Slot.bInFlight = true;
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
	Slot->bReady = true;
	Slot->bValid = Results.Num() == 1 && Results[0].SampleSuccess;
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
	}
	if (StatsStart <= 0.0)
	{
		StatsStart = Now;
	}
	else if (Now - StatsStart >= StatsEveryS)
	{
		UE_LOG(LogAzosIG, Display, TEXT("Stats: %.1f fps over %.0f s, slowest frame %.1f ms, host %.1f Hz, view %s, Google tiles today %lld month %lld"),
			StatsFrames / (Now - StatsStart), Now - StatsStart, StatsWorstS * 1000.0, Link.GetHostRate(), ViewName(View), Budget.GetToday(),
			Budget.GetMonth());
		StatsStart = Now;
		StatsFrames = 0;
		StatsWorstS = 0.0;
	}

	UpdateTileBudget(Now);
	TArray<AzosCigi::FHotReq> Requests;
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
	}
	if (FlatGround->IsVisible() && Georeference != nullptr && Ownship != nullptr)
	{
		// at the origin's elevation under the ownship: the Earth curves away from a fixed plane
		const FVector P = Ownship->GetLonLatMsl();
		const FVector At = Georeference->TransformLongitudeLatitudeHeightPositionToUnreal(FVector(P.X, P.Y, Host.OriginElevM + Geoid()));
		FlatGround->SetWorldLocationAndRotation(At, Georeference->ComputeEastSouthUpToUnrealTransformation(At).Rotator());
	}
	HandleInput(DeltaSeconds);
	UpdateScreenshots(Now);
	UpdateCamera(DeltaSeconds);

	// One IG frame: Start of Frame and the HOT answers that are ready
	if (Link.HasHost())
	{
		TArray<AzosCigi::FHotResp> Responses;
		CollectHotResponses(Responses);
		Link.SendFrame(IgFrame++, Responses);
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
	if (PC->WasInputKeyJustPressed(EKeys::H))
	{
		bHud = !bHud;
	}
	if (PC->WasInputKeyJustPressed(EKeys::C))
	{
		HeadYaw = HeadPitch = 0.0f;
		CockpitZoom = 1.0f;
	}
	if (PC->WasInputKeyJustPressed(EKeys::M) && Ownship != nullptr)
	{
		bAudio = !bAudio;
		Ownship->SetSoundEnabled(bAudio);
	}
	if (PC->WasInputKeyJustPressed(EKeys::Escape))
	{
		PC->ConsoleCommand(TEXT("quit"));
	}
	// The host's view command wins until a key chooses another view
	if (Host.ViewModeSerial != SeenViewSerial)
	{
		SeenViewSerial = Host.ViewModeSerial;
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
		const double Speed = FreeSpeedMps * (PC->IsInputKeyDown(EKeys::LeftShift) ? FreeFastFactor : 1.0) * CmPerM * Dt;
		const FRotationMatrix M(FreeRotation);
		FVector Move = FVector::ZeroVector;
		Move += M.GetUnitAxis(EAxis::X) * ((PC->IsInputKeyDown(EKeys::W) ? 1.0 : 0.0) - (PC->IsInputKeyDown(EKeys::S) ? 1.0 : 0.0));
		Move += M.GetUnitAxis(EAxis::Y) * ((PC->IsInputKeyDown(EKeys::D) ? 1.0 : 0.0) - (PC->IsInputKeyDown(EKeys::A) ? 1.0 : 0.0));
		Move += FVector::UpVector * ((PC->IsInputKeyDown(EKeys::E) ? 1.0 : 0.0) - (PC->IsInputKeyDown(EKeys::Q) ? 1.0 : 0.0));
		FreeLocation += Move * Speed;
	}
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
		const FString Request = FPaths::Combine(ShotDir, ShotRequestFile);
		FString Name;
		if (!FPaths::FileExists(Request) || !FFileHelper::LoadFileToString(Name, *Request))
		{
			return;
		}
		IFileManager::Get().Delete(*Request, false, true, true);
		Name = FPaths::MakeValidFileName(Name.TrimStartAndEnd(), TEXT('_'));
		if (Name.IsEmpty())
		{
			Name = FString::Printf(TEXT("ig_%02d"), ShotCount);
		}
		const FString File = FPaths::Combine(ShotDir, Name + TEXT(".png"));
		FScreenshotRequest::RequestScreenshot(File, true, false);
		UE_LOG(LogAzosIG, Display, TEXT("Screenshot %s"), *File);
		++ShotCount;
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

void AAzosIGDirector::UpdateCamera(float Dt)
{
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
	switch (View)
	{
	case EView::Cockpit:
	{
		HeadYaw = FMath::Clamp(HeadYaw + MouseX * MouseLookDegPerCount, -160.0f, 160.0f);
		HeadPitch = FMath::Clamp(HeadPitch + MouseY * MouseLookDegPerCount, -80.0f, 60.0f);
		CockpitZoom = FMath::Clamp(CockpitZoom * FMath::Pow(0.9f, Wheel), 0.2f, 1.5f);
		Location = Own.TransformPosition(Ownship->GetEyeLocal());
		Rotation = (Own.GetRotation() * FRotator(HeadPitch, HeadYaw, 0.0f).Quaternion()).Rotator();
		const float HostFov = Host.bHaveViewDef ? (Host.ViewDef.Right - Host.ViewDef.Left) : 90.0f;
		Fov = FMath::Clamp(HostFov * CockpitZoom, 5.0f, 170.0f);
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
		Location = OwnAt + (-Horizontal(ChaseHeading) + Up * ChaseHeightRatio) * ChaseDistanceM * CmPerM;
		LookRotation(Location, OwnAt + Up * CmPerM, Up, Rotation);
		break;
	}
	case EView::Orbit:
	{
		if (FMath::Abs(MouseX) + FMath::Abs(MouseY) > 0.0f)
		{
			OrbitYaw += MouseX * OrbitDegPerCount;
			OrbitPitch = FMath::Clamp(OrbitPitch - MouseY * OrbitDegPerCount, -5.0, 85.0);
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
		Location = OwnAt + Dir * OrbitDistanceM * CmPerM;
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
		LookRotation(Location, OwnAt, Up, Rotation);
		const double DistM = FMath::Max((OwnAt - Location).Size() / CmPerM, 1.0);
		TowerZoom = FMath::Clamp(TowerZoom * FMath::Pow(0.9, Wheel), 0.1, 10.0);
		Fov = static_cast<float>(FMath::Clamp(FMath::RadiansToDegrees(2.0 * FMath::Atan(TowerSpanM * TowerZoom / DistM)), 1.0, 90.0));
		break;
	}
	case EView::Free:
	default:
		Location = FreeLocation;
		Rotation = FreeRotation;
		break;
	}
	CameraPawn->SetView(Location, Rotation, Fov);
	LastCameraLocation = Location;
	LastCameraRotation = Rotation;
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
	}
	if (Ownship != nullptr && Host.bHaveEntity)
	{
		const FVector P = Ownship->GetLonLatMsl();
		const TCHAR* State = Host.SimState == ESimState::Paused ? TEXT("paused") : (Host.SimState == ESimState::Crashed ? TEXT("crashed") : TEXT("running"));
		Out.Add(FString::Printf(TEXT("ownship %.6f %s %.6f %s | %.1f m MSL | heading %03.0f | Nr %.0f %% | simulation %s | view %s (%s)"),
			FMath::Abs(P.Y), P.Y >= 0 ? TEXT("N") : TEXT("S"), FMath::Abs(P.X), P.X >= 0 ? TEXT("E") : TEXT("W"), P.Z,
			Ownship->GetTrueHeadingDeg(), Ownship->GetRotorNrPct(), State, ViewName(View), bLocalView ? TEXT("local") : TEXT("host")));
	}
	const FString World = Tileset != nullptr
		? FString::Printf(TEXT("Google Photorealistic 3D Tiles (key from %s)%s"), *KeySource, bTilesFailed ? TEXT(" - LOAD FAILED, see the log") : TEXT(""))
		: (bGoogleCapped ? FString(TEXT("flat ground (Google 3D Tiles off: cap)"))
						 : FString(TEXT("flat ground (no Google Map Tiles key: see README)")));
	const FString Datum = Host.bGeoidKnown ? FString::Printf(TEXT("geoid %.1f m (host)"), Host.GeoidM)
		: (Tileset == nullptr ? FString(TEXT("MSL = ellipsoid")) : (bDatumKnown ? FString::Printf(TEXT("geoid %.1f m (fitted at the origin)"), DatumM) : FString(TEXT("fitting the datum ..."))));
	const FString Ground = bOwnGroundValid ? FString::Printf(TEXT("terrain below %.1f m MSL"), OwnGroundEllipsoidM - Geoid()) : FString(TEXT("terrain below: -"));
	Out.Add(FString::Printf(TEXT("world: %s | %s | %s"), *World, *Datum, *Ground));
	if (Environment != nullptr)
	{
		Out.Add(Environment->Describe());
	}
	Out.Add(TEXT("1 cockpit  2 chase  3 orbit  4 tower  5 free  0 host's view | mouse look | wheel zoom | WASD QE fly (Shift fast) | C centre | M sound | H hide | Esc quit"));
}
