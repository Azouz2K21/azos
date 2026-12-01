// Sky, sun, fog, clouds, rain and wet surfaces. See AzosEnvironment.h and docs/icd/cigi-ig.md.
#include "AzosEnvironment.h"

#include "AzosAssets.h"
#include "AzosIG.h"
#include "CesiumGlobeAnchorComponent.h"
#include "CesiumSunSky.h"
#include "Components/ExponentialHeightFogComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/PostProcessComponent.h"
#include "Components/VolumetricCloudComponent.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace
{
	constexpr double KoschmiederContrast = 3.912;       // -ln(0.02): visibility = 3.912 / extinction
	constexpr double FogDensityPerExtinction = 10.0;     // UE fog density is base-2 extinction per 10 m (density / 1000 per cm, exp2)
	constexpr double FogScaleHeightM = 1000.0;           // haze
	constexpr double FogScaleHeightLowM = 150.0;         // fog (visibility below 1 km)
	constexpr double FogLowVisibilityM = 1000.0;
	constexpr float FogDensityMax = 0.5f;
	constexpr double Ln2 = 0.69314718055994531;
	constexpr double CmPerM = AzosIG::CmPerM;
	constexpr int32 MaxDrops = 2000;
	constexpr double RainBoxHalfM = 15.0;
	constexpr double RainBoxHalfHeightM = 10.0;
	constexpr double RainFallMps = 9.0;
	constexpr double StreakExposureS = 1.0 / 60.0;
	constexpr double StreakMinM = 0.25;
	constexpr double StreakMaxM = 3.0;
	constexpr double StreakWidth = 0.004;              // scale of the 1 m engine cylinder: 4 mm
	const TCHAR* const CloudMaterialPath = TEXT("/Engine/EngineSky/VolumetricClouds/m_SimpleVolumetricCloud_Inst.m_SimpleVolumetricCloud_Inst");

	double WrapAround(double V, double Half)
	{
		const double Span = 2.0 * Half;
		return V - Span * FMath::FloorToDouble((V + Half) / Span);
	}
}

AAzosEnvironment::AAzosEnvironment()
{
	PrimaryActorTick.bCanEverTick = false; // driven by AAzosIGDirector
	Root = CreateDefaultSubobject<USceneComponent>(TEXT("Environment"));
	RootComponent = Root;
	GlobeAnchor = CreateDefaultSubobject<UCesiumGlobeAnchorComponent>(TEXT("GlobeAnchor"));
	Fog = CreateDefaultSubobject<UExponentialHeightFogComponent>(TEXT("HeightFog"));
	Fog->SetupAttachment(Root);
	Clouds = CreateDefaultSubobject<UVolumetricCloudComponent>(TEXT("VolumetricCloud"));
	Clouds->SetupAttachment(Root);
	PostProcess = CreateDefaultSubobject<UPostProcessComponent>(TEXT("PostProcess"));
	PostProcess->SetupAttachment(Root);
	PostProcess->bUnbound = true;
}

void AAzosEnvironment::BeginPlay()
{
	Super::BeginPlay();
	Sun = GetWorld()->SpawnActor<ACesiumSunSky>();
	if (Sun == nullptr)
	{
		UE_LOG(LogAzosIG, Error, TEXT("Environment: cannot spawn the Cesium sun and sky"));
	}
	Fog->SetVolumetricFog(true);
	if (UMaterialInterface* CloudMat = LoadObject<UMaterialInterface>(nullptr, CloudMaterialPath, nullptr, LOAD_NoWarn | LOAD_Quiet))
	{
		Clouds->SetMaterial(CloudMat);
	}
	Clouds->SetVisibility(false);

	WetGround = AzosAssets::Effect(this, TEXT("M_AzosWetGround"));
	if (WetGround != nullptr)
	{
		PostProcess->Settings.WeightedBlendables.Array.Add(FWeightedBlendable(0.0f, WetGround));
	}

	UStaticMesh* Streak = AzosAssets::EngineMesh(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
	if (Streak != nullptr)
	{
		RainDrops = NewObject<UInstancedStaticMeshComponent>(this, TEXT("RainDrops"));
		RainDrops->SetupAttachment(Root);
		RainDrops->SetUsingAbsoluteLocation(true);
		RainDrops->SetUsingAbsoluteRotation(true);
		RainDrops->SetUsingAbsoluteScale(true);
		RainDrops->SetStaticMesh(Streak);
		UMaterialInterface* RainMat = AzosAssets::Effect(this, TEXT("M_AzosRain"));
		RainDrops->SetMaterial(0, RainMat != nullptr ? RainMat : static_cast<UMaterialInterface*>(AzosAssets::Paint(this, FLinearColor(0.5f, 0.55f, 0.6f), 0.2f)));
		RainDrops->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		RainDrops->SetCastShadow(false);
		RainDrops->RegisterComponent();
		for (int32 I = 0; I < MaxDrops; ++I)
		{
			RainDrops->AddInstance(FTransform(FRotator::ZeroRotator, FVector::ZeroVector, FVector::ZeroVector), true);
		}
	}
}

void AAzosEnvironment::ApplyHostState(const FAzosHostState& S, double GeoidM)
{
	if (S.OriginLat != AppliedOriginLat || S.OriginLon != AppliedOriginLon)
	{
		// The fog's base height is the origin's ground
		GlobeAnchor->MoveToLongitudeLatitudeHeight(FVector(S.OriginLon, S.OriginLat, S.OriginElevM + GeoidM));
		AppliedOriginLat = S.OriginLat;
		AppliedOriginLon = S.OriginLon;
	}
	if (S.EnvSerial == AppliedSerial)
	{
		return;
	}
	AppliedSerial = S.EnvSerial;
	ApplySun(S);
	ApplyFogAndClouds(S, GeoidM);
}

void AAzosEnvironment::ApplySun(const FAzosHostState& S)
{
	if (Sun == nullptr || !S.bHaveCelestial)
	{
		return;
	}
	const AzosCigi::FCelestial& C = S.Celestial;
	Sun->TimeZone = 0.0; // the host sends UTC
	Sun->UseDaylightSavingTime = false;
	Sun->SolarTime = C.Hour + C.Minute / 60.0;
	if (C.DateValid)
	{
		Sun->Month = static_cast<int32>(C.Date / 1000000u);
		Sun->Day = static_cast<int32>((C.Date / 10000u) % 100u);
		Sun->Year = static_cast<int32>(C.Date % 10000u);
	}
	Sun->UpdateSun();
}

void AAzosEnvironment::ApplyFogAndClouds(const FAzosHostState& S, double GeoidM)
{
	VisibilityM = S.bHaveAtmos ? FMath::Max(S.Atmos.Visibility, 10.0f) : 20000.0f;
	WindMps = S.bHaveAtmos ? S.Atmos.WindH : 0.0f;
	WindFromDeg = S.bHaveAtmos ? S.Atmos.WindDir : 0.0f;
	const double Extinction = KoschmiederContrast / VisibilityM;
	// natural extinction (Koschmieder) to UE's base 2: divide by ln 2
	Fog->SetFogDensity(FMath::Min(static_cast<float>(Extinction * FogDensityPerExtinction / Ln2), FogDensityMax));
	const double ScaleHeight = VisibilityM < FogLowVisibilityM ? FogScaleHeightLowM : FogScaleHeightM;
	// UE halves the density every 1000 / falloff cm: falloff = 1000 / (100 x scale height x ln 2)
	Fog->SetFogHeightFalloff(static_cast<float>(1000.0 / (CmPerM * ScaleHeight * Ln2)));

	const bool bCloud = S.bHaveCloud && S.Cloud.Enable && S.Cloud.Coverage > 0.0f;
	Clouds->SetVisibility(bCloud);
	if (bCloud)
	{
		Clouds->SetLayerBottomAltitude(static_cast<float>((S.Cloud.Base + GeoidM) / 1000.0));
		Clouds->SetLayerHeight(FMath::Max(S.Cloud.Thickness, 100.0f) / 1000.0f);
	}
	Rain = (S.bHaveRain && S.Rain.Enable) ? FMath::Clamp(S.Rain.Coverage / 100.0f, 0.0f, 1.0f) : 0.0f;
	if (WetGround != nullptr && PostProcess->Settings.WeightedBlendables.Array.Num() > 0)
	{
		PostProcess->Settings.WeightedBlendables.Array[0].Weight = Rain > 0.0f ? 1.0f : 0.0f;
		WetGround->SetScalarParameterValue(TEXT("Wetness"), Rain);
	}

	const AzosCigi::FCelestial& C = S.Celestial;
	Line = FString::Printf(TEXT("%02u:%02u UTC %02u.%02u.%04u | vis %.1f km | wind %03.0f/%.0f m/s | cloud %s | rain %.2f"),
		C.Hour, C.Minute, (C.Date / 10000u) % 100u, C.Date / 1000000u, C.Date % 10000u, VisibilityM / 1000.0f, WindFromDeg, WindMps,
		bCloud ? *FString::Printf(TEXT("%.0f %% base %.0f m"), S.Cloud.Coverage, S.Cloud.Base) : TEXT("none"), Rain);
}

void AAzosEnvironment::UpdateCamera(const FVector& CameraLocation, float DeltaSeconds)
{
	if (RainDrops == nullptr)
	{
		return;
	}
	const float Dt = FMath::Clamp(DeltaSeconds, 0.0f, 0.1f);
	const FVector CameraVel = (bHaveLastCamera && Dt > 0.0f) ? (CameraLocation - LastCamera) / Dt : FVector::ZeroVector;
	LastCamera = CameraLocation;
	bHaveLastCamera = true;
	const int32 Want = FMath::RoundToInt(MaxDrops * Rain);
	while (Drops.Num() < Want)
	{
		Drops.Add(CameraLocation + FVector(FMath::FRandRange(-RainBoxHalfM, RainBoxHalfM), FMath::FRandRange(-RainBoxHalfM, RainBoxHalfM),
									   FMath::FRandRange(-RainBoxHalfHeightM, RainBoxHalfHeightM)) * CmPerM);
	}
	if (Drops.Num() > Want)
	{
		Drops.SetNum(Want);
	}
	// Air moves towards (wind from + 180 deg); at the georeference origin Unreal +X is east, +Y south.
	const double FromRad = FMath::DegreesToRadians(WindFromDeg);
	const FVector Velocity = FVector(-FMath::Sin(FromRad) * WindMps, FMath::Cos(FromRad) * WindMps, -RainFallMps) * CmPerM;
	const FVector Relative = Velocity - CameraVel;
	const double StreakM = FMath::Clamp(Relative.Size() / CmPerM * StreakExposureS, StreakMinM, StreakMaxM);
	const FRotator Along = FRotationMatrix::MakeFromZ(Relative.IsNearlyZero() ? FVector::UpVector : Relative).Rotator();
	const FVector Scale(StreakWidth, StreakWidth, StreakM);
	for (int32 I = 0; I < MaxDrops; ++I)
	{
		if (I < Drops.Num())
		{
			FVector Rel = Drops[I] + Velocity * Dt - CameraLocation;
			Rel.X = WrapAround(Rel.X, RainBoxHalfM * CmPerM);
			Rel.Y = WrapAround(Rel.Y, RainBoxHalfM * CmPerM);
			Rel.Z = WrapAround(Rel.Z, RainBoxHalfHeightM * CmPerM);
			Drops[I] = CameraLocation + Rel;
			RainDrops->UpdateInstanceTransform(I, FTransform(Along, Drops[I], Scale), true, false, true);
		}
		else
		{
			RainDrops->UpdateInstanceTransform(I, FTransform(FRotator::ZeroRotator, FVector::ZeroVector, FVector::ZeroVector), true, false, true);
		}
	}
	RainDrops->MarkRenderStateDirty();
}

FString AAzosEnvironment::Describe() const
{
	return Line.IsEmpty() ? FString(TEXT("waiting for the host's weather")) : Line;
}
