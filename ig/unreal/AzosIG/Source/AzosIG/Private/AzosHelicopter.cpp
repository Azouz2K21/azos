// The ownship. See AzosHelicopter.h and docs/icd/cigi-ig.md (articulated parts and components).
#include "AzosHelicopter.h"

#include "AzosAssets.h"
#include "AzosIG.h"
#include "AzosMeshBuilder.h"
#include "AzosRotorSynth.h"
#include "CesiumGeoreference.h"
#include "CesiumGlobeAnchorComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/SpotLightComponent.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "ProceduralMeshComponent.h"

namespace
{
	using namespace AzosIG;

	constexpr double EarthRadiusM = 6371000.0;     // extrapolation over a fraction of a second
	constexpr double MaxExtrapolationS = 0.25;     // hold the last state if the host stops
	constexpr double BlurOnPct = 40.0;             // rotor speed above which the disc replaces the blades
	constexpr int32 MaxPuffs = 160;
	constexpr double DustHeightM = 2.0 * 2.0 * RotorRadiusM; // downwash reaches the ground below two diameters
	constexpr double DustNrOnPct = 50.0;
	constexpr double DustSpawnPerS = 60.0;
	constexpr double StrobePeriodS = 1.0;
	constexpr double BeaconOnS = 0.08;
	constexpr double StrobeOnS = 0.05;
	constexpr double SoundFullM = 30.0;
	constexpr float McpW = 450000.0f;              // maximum continuous power: sound level of the blade slap

	// Light colours and intensities (candela) and reach (m)
	const FLinearColor Red(1.0f, 0.05f, 0.03f);
	const FLinearColor Green(0.05f, 1.0f, 0.2f);
	const FLinearColor White(1.0f, 0.97f, 0.92f);
	constexpr float NavCd = 40.0f;
	constexpr float NavReachM = 8.0f;
	constexpr float StrobeCd = 4000.0f;
	constexpr float StrobeReachM = 25.0f;
	constexpr float LandingCd = 150000.0f;
	constexpr float LandingReachM = 300.0f;
	constexpr float SearchCd = 600000.0f;
	constexpr float SearchReachM = 600.0f;

	FVector Cm(double X, double Y, double Z) { return FVector(X, Y, Z) * CmPerM; }
}

AAzosHelicopter::AAzosHelicopter()
{
	PrimaryActorTick.bCanEverTick = false; // driven by AAzosIGDirector
	Ownship = CreateDefaultSubobject<USceneComponent>(TEXT("Ownship"));
	RootComponent = Ownship;
	GlobeAnchor = CreateDefaultSubobject<UCesiumGlobeAnchorComponent>(TEXT("GlobeAnchor"));
}

void AAzosHelicopter::BeginPlay()
{
	Super::BeginPlay();
	GlobeAnchor->SetAdjustOrientationForGlobeWhenMoving(false);
	BuildModel();
}

USceneComponent* AAzosHelicopter::Node(const TCHAR* Name, USceneComponent* Parent, const FVector& LocationM, const FRotator& Rotation)
{
	USceneComponent* C = NewObject<USceneComponent>(this, Name);
	C->SetupAttachment(Parent);
	C->SetRelativeLocationAndRotation(LocationM * CmPerM, Rotation);
	C->RegisterComponent();
	AddInstanceComponent(C);
	return C;
}

UProceduralMeshComponent* AAzosHelicopter::MeshNode(const TCHAR* Name, USceneComponent* Parent, const FVector& LocationM)
{
	UProceduralMeshComponent* M = NewObject<UProceduralMeshComponent>(this, Name);
	M->SetupAttachment(Parent);
	M->SetRelativeLocation(LocationM * CmPerM);
	M->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	M->bUseAsyncCooking = true;
	M->RegisterComponent();
	AddInstanceComponent(M);
	return M;
}

void AAzosHelicopter::BuildModel()
{
	UMaterialInstanceDynamic* Body = AzosAssets::Paint(this, FLinearColor(0.80f, 0.42f, 0.03f), 0.35f);
	UMaterialInstanceDynamic* Dark = AzosAssets::Paint(this, FLinearColor(0.04f, 0.04f, 0.045f), 0.6f);
	UMaterialInstanceDynamic* Metal = AzosAssets::Paint(this, FLinearColor(0.55f, 0.56f, 0.58f), 0.3f, 1.0f);
	UMaterialInstanceDynamic* BladePaint = AzosAssets::Paint(this, FLinearColor(0.07f, 0.07f, 0.07f), 0.5f);
	PaintMaterials = { Body, Dark, Metal, BladePaint };

	// Fuselage: cabin, cowling, tail boom, fenestron shroud, fin, stabiliser; dark details
	Fuselage = MeshNode(TEXT("Fuselage"), Ownship);
	{
		FAzosMeshBuilder B;
		B.Ellipsoid(FVector(0.5, 0, 0.05), FVector(2.4, 0.95, 0.95));
		B.Box(FVector(-0.7, 0, 1.0), FVector(1.2, 0.5, 0.25));
		B.Cylinder(FVector(-1.6, 0, 0.45), FVector(-5.9, 0, 0.65), 0.42, 0.22);
		B.Tube(FVector(-6.15, 0, 0.75), FVector(0, 1, 0), 0.5, 0.72, 0.32);
		B.Box(FVector(-6.65, 0, 1.6), FVector(0.4, 0.05, 0.7), FRotator(-25, 0, 0));
		B.Box(FVector(-4.8, 0, 0.62), FVector(0.25, 1.05, 0.03));
		B.Box(FVector(-4.8, -1.08, 0.7), FVector(0.22, 0.02, 0.17));
		B.Box(FVector(-4.8, 1.08, 0.7), FVector(0.22, 0.02, 0.17));
		B.Commit(Fuselage, 0, Body);
		FAzosMeshBuilder D;
		D.Cylinder(FVector(-1.3, -0.4, 1.05), FVector(-1.75, -0.55, 1.22), 0.13, 0.15);
		D.Cylinder(FVector(-1.3, 0.4, 1.05), FVector(-1.75, 0.55, 1.22), 0.13, 0.15);
		D.Cylinder(FVector(0.25, 0, 0.8), FVector(0.25, 0, 0.95), 0.045, 0.045);   // servo housings
		D.Cylinder(FVector(-0.125, -0.2165, 0.8), FVector(-0.125, -0.2165, 0.95), 0.045, 0.045);
		D.Cylinder(FVector(-0.125, 0.2165, 0.8), FVector(-0.125, 0.2165, 0.95), 0.045, 0.045);
		D.Commit(Fuselage, 1, Dark);
	}
	Glass = MeshNode(TEXT("Glass"), Ownship);
	{
		FAzosMeshBuilder G;
		G.Ellipsoid(FVector(1.55, 0, 0.3), FVector(1.25, 0.88, 0.78));
		G.Commit(Glass, 0, AzosAssets::Glass(this));
	}
	CockpitFrame = MeshNode(TEXT("CockpitFrame"), Ownship);
	{
		FAzosMeshBuilder F;
		F.Box(FVector(2.55, 0, -0.05), FVector(0.12, 0.8, 0.18));                 // instrument panel
		F.Box(FVector(2.5, -0.82, 0.45), FVector(0.035, 0.035, 0.55), FRotator(0, 0, 0));
		F.Box(FVector(2.5, 0.82, 0.45), FVector(0.035, 0.035, 0.55));
		F.Box(FVector(2.75, 0, 0.3), FVector(0.03, 0.03, 0.42));                    // centre post
		F.Box(FVector(2.0, 0, 1.02), FVector(0.65, 0.88, 0.03));                    // roof
		F.Box(FVector(1.45, -0.9, 0.45), FVector(0.035, 0.035, 0.55));             // door frames
		F.Box(FVector(1.45, 0.9, 0.45), FVector(0.035, 0.035, 0.55));
		F.Box(FVector(1.9, 0, -0.78), FVector(0.9, 0.9, 0.02));                    // floor
		F.Commit(CockpitFrame, 0, Dark);
		CockpitFrame->SetVisibility(false);
	}

	// Main rotor
	UProceduralMeshComponent* Mast = MeshNode(TEXT("Mast"), Ownship);
	{
		FAzosMeshBuilder M;
		M.Cylinder(FVector(0, 0, 1.15), FVector(0, 0, HubHeightM), 0.1, 0.09);
		M.Commit(Mast, 0, Metal);
	}
	MainHub = Node(TEXT("MR_Hub"), Ownship, FVector(0, 0, HubHeightM));
	{
		UProceduralMeshComponent* HubMesh = MeshNode(TEXT("MR_HubMesh"), MainHub);
		FAzosMeshBuilder H;
		H.Cylinder(FVector(0, 0, -0.08), FVector(0, 0, 0.12), 0.28, 0.2);
		H.Cylinder(FVector(0, 0, 0.12), FVector(0, 0, 0.25), 0.08, 0.05);
		H.Commit(HubMesh, 0, Metal);
	}
	for (int32 K = 0; K < MainBlades; ++K)
	{
		// Blade 1 over the tail at azimuth 0; the rotor turns counter-clockwise seen from above
		const FString RootName = FString::Printf(TEXT("MR_Blade%d"), K + 1);
		USceneComponent* Root = Node(*RootName, MainHub, FVector::ZeroVector, FRotator(0.0, 180.0 - 90.0 * K, 0.0));
		UProceduralMeshComponent* BladeMesh = MeshNode(*(RootName + TEXT("_Mesh")), Root);
		FAzosMeshBuilder B;
		B.Blade(0.25, RotorRadiusM, 0.32, 0.28, 0.04);
		B.Commit(BladeMesh, 0, BladePaint);
		BladeRoots.Add(Root);
		BladeMeshes.Add(BladeMesh);
	}
	RotorDisc = MeshNode(TEXT("RotorDisc"), Ownship, FVector(0, 0, HubHeightM));
	{
		UMaterialInstanceDynamic* DiscMat = AzosAssets::Effect(this, TEXT("M_AzosRotorDisc"));
		bHaveDiscMaterial = DiscMat != nullptr;
		FAzosMeshBuilder D;
		D.Disc(FVector::ZeroVector, RotorRadiusM);
		D.Commit(RotorDisc, 0, DiscMat);
		RotorDisc->SetVisibility(false);
		RotorDisc->SetCastShadow(false);
	}
	Swashplate = Node(TEXT("Swashplate"), Ownship, FVector(0, 0, 1.12));
	SwashRest = Swashplate->GetRelativeLocation();
	{
		UProceduralMeshComponent* SwashMesh = MeshNode(TEXT("SwashplateMesh"), Swashplate);
		FAzosMeshBuilder S;
		S.Cylinder(FVector(0, 0, -0.02), FVector(0, 0, 0.02), 0.3, 0.3, 24);
		S.Commit(SwashMesh, 0, Metal);
	}
	const FVector ServoAt[Servos] = { FVector(0.25, 0, 0.95), FVector(-0.125, -0.2165, 0.95), FVector(-0.125, 0.2165, 0.95), FVector(-1.9, 0, 0.75) };
	const TCHAR* ServoNames[Servos] = { TEXT("Servo_Fwd"), TEXT("Servo_Left"), TEXT("Servo_Right"), TEXT("Servo_Tail") };
	for (int32 K = 0; K < Servos; ++K)
	{
		USceneComponent* Rod = Node(ServoNames[K], Ownship, ServoAt[K]);
		UProceduralMeshComponent* RodMesh = MeshNode(*(FString(ServoNames[K]) + TEXT("_Mesh")), Rod);
		FAzosMeshBuilder R;
		R.Cylinder(FVector(0, 0, 0), FVector(0, 0, 0.15), 0.022, 0.022, 10);
		R.Commit(RodMesh, 0, Metal);
		ServoRods.Add(Rod);
		ServoRest.Add(Rod->GetRelativeLocation());
	}

	// Fenestron: ten blades in the x-z plane turning about the lateral axis
	TailHub = Node(TEXT("TR_Hub"), Ownship, FVector(-6.15, 0, 0.75));
	{
		UProceduralMeshComponent* Fan = MeshNode(TEXT("TR_Blades"), TailHub);
		FAzosMeshBuilder T;
		T.Cylinder(FVector(0, -0.1, 0), FVector(0, 0.1, 0), 0.09, 0.09, 16);
		for (int32 I = 0; I < 10; ++I)
		{
			const double A = 36.0 * I;
			const FVector Dir(FMath::Cos(FMath::DegreesToRadians(A)), 0.0, FMath::Sin(FMath::DegreesToRadians(A)));
			T.Box(Dir * 0.29, FVector(0.2, 0.012, 0.045), FRotator(A, 0, 0));
		}
		T.Commit(Fan, 0, Dark);
	}

	// Cockpit controls (seen in the cockpit view)
	Cyclic = Node(TEXT("Cyclic"), Ownship, FVector(1.55, 0.45, -0.6));
	Collective = Node(TEXT("Collective"), Ownship, FVector(1.15, 0.12, -0.55));
	PedalLeft = Node(TEXT("Pedal_Left"), Ownship, FVector(2.25, 0.3, -0.72));
	PedalRight = Node(TEXT("Pedal_Right"), Ownship, FVector(2.25, 0.6, -0.72));
	PedalLeftRest = PedalLeft->GetRelativeLocation();
	PedalRightRest = PedalRight->GetRelativeLocation();
	{
		FAzosMeshBuilder C;
		C.Cylinder(FVector(0, 0, 0), FVector(0, 0, 0.62), 0.018, 0.015, 10);
		C.Box(FVector(0, 0, 0.67), FVector(0.03, 0.025, 0.06));
		C.Commit(MeshNode(TEXT("CyclicMesh"), Cyclic), 0, Dark);
		FAzosMeshBuilder L;
		L.Cylinder(FVector(0, 0, 0), FVector(0.55, 0, 0), 0.02, 0.02, 10);
		L.Box(FVector(0.6, 0, 0), FVector(0.06, 0.03, 0.03));
		L.Commit(MeshNode(TEXT("CollectiveMesh"), Collective), 0, Dark);
		FAzosMeshBuilder P;
		P.Box(FVector::ZeroVector, FVector(0.03, 0.05, 0.09));
		P.Commit(MeshNode(TEXT("PedalLeftMesh"), PedalLeft), 0, Dark);
		P.Commit(MeshNode(TEXT("PedalRightMesh"), PedalRight), 0, Dark);
	}

	// Skid gear
	Skids = Node(TEXT("Skids"), Ownship, FVector::ZeroVector);
	SkidsRest = Skids->GetRelativeLocation();
	{
		FAzosMeshBuilder K;
		for (int32 Side = -1; Side <= 1; Side += 2)
		{
			const double Y = 1.05 * Side;
			K.Cylinder(FVector(-1.25, Y, SkidHeightM), FVector(1.55, Y, SkidHeightM), 0.045, 0.045, 10);
			K.Cylinder(FVector(1.55, Y, SkidHeightM), FVector(1.85, Y, SkidHeightM + 0.22), 0.045, 0.04, 10);
			K.Cylinder(FVector(0.9, Y, SkidHeightM), FVector(0.9, 0.55 * Side, -0.75), 0.04, 0.04, 10);
			K.Cylinder(FVector(-0.8, Y, SkidHeightM), FVector(-0.8, 0.55 * Side, -0.75), 0.04, 0.04, 10);
		}
		K.Commit(MeshNode(TEXT("SkidsMesh"), Skids), 0, Metal);
	}

	// Searchlight and landing light
	Searchlight = Node(TEXT("Searchlight"), Ownship, FVector(2.0, 0.45, -0.85), FRotator(-20.0, 0.0, 0.0));
	{
		FAzosMeshBuilder S;
		S.Cylinder(FVector(-0.05, 0, 0), FVector(0.22, 0, 0), 0.11, 0.14, 16);
		S.Commit(MeshNode(TEXT("SearchlightMesh"), Searchlight), 0, Dark);
		SearchlightBeam = NewObject<USpotLightComponent>(this, TEXT("SearchlightBeam"));
		SearchlightBeam->SetupAttachment(Searchlight);
		SearchlightBeam->SetRelativeLocation(Cm(0.25, 0, 0));
		SearchlightBeam->SetIntensityUnits(ELightUnits::Candelas);
		SearchlightBeam->SetIntensity(SearchCd);
		SearchlightBeam->SetLightColor(White);
		SearchlightBeam->SetInnerConeAngle(2.0f);
		SearchlightBeam->SetOuterConeAngle(5.0f);
		SearchlightBeam->SetAttenuationRadius(SearchReachM * CmPerM);
		SearchlightBeam->SetVolumetricScatteringIntensity(1.5f);
		SearchlightBeam->SetCastShadows(false);
		SearchlightBeam->RegisterComponent();
		SearchlightBeam->SetVisibility(false);
	}
	LandingLight = NewObject<USpotLightComponent>(this, TEXT("LandingLight"));
	LandingLight->SetupAttachment(Ownship);
	LandingLight->SetRelativeLocationAndRotation(Cm(2.6, 0, -0.7), FRotator(-12.0, 0.0, 0.0));
	LandingLight->SetIntensityUnits(ELightUnits::Candelas);
	LandingLight->SetIntensity(LandingCd);
	LandingLight->SetLightColor(White);
	LandingLight->SetInnerConeAngle(8.0f);
	LandingLight->SetOuterConeAngle(18.0f);
	LandingLight->SetAttenuationRadius(LandingReachM * CmPerM);
	LandingLight->SetVolumetricScatteringIntensity(1.0f);
	LandingLight->SetCastShadows(false);
	LandingLight->RegisterComponent();
	LandingLight->SetVisibility(false);

	// Navigation lights and strobes, with glowing bulbs (one bulb section per light)
	struct FLamp
	{
		const TCHAR* Name;
		FVector At;
		FLinearColor Color;
		bool bStrobe;
	};
	const FLamp Lamps[] = {
		{ TEXT("Nav_Left"), FVector(-4.8, -1.12, 0.62), Red, false },
		{ TEXT("Nav_Right"), FVector(-4.8, 1.12, 0.62), Green, false },
		{ TEXT("Nav_Tail"), FVector(-6.95, 0, 1.0), White, false },
		{ TEXT("Strobe_Top"), FVector(-0.7, 0, 1.3), Red, true },
		{ TEXT("Strobe_Left"), FVector(-4.8, -1.12, 0.72), White, true },
		{ TEXT("Strobe_Right"), FVector(-4.8, 1.12, 0.72), White, true },
	};
	Bulbs = MeshNode(TEXT("Bulbs"), Ownship);
	Bulbs->SetCastShadow(false);
	int32 Section = 0;
	for (const FLamp& L : Lamps)
	{
		UPointLightComponent* P = NewObject<UPointLightComponent>(this, L.Name);
		P->SetupAttachment(Ownship);
		P->SetRelativeLocation(L.At * CmPerM);
		P->SetIntensityUnits(ELightUnits::Candelas);
		P->SetIntensity(L.bStrobe ? StrobeCd : NavCd);
		P->SetLightColor(L.Color);
		P->SetAttenuationRadius((L.bStrobe ? StrobeReachM : NavReachM) * CmPerM);
		P->SetCastShadows(false);
		P->RegisterComponent();
		P->SetVisibility(false);
		(L.bStrobe ? Strobes : NavLights).Add(P);
		FAzosMeshBuilder B;
		B.Ellipsoid(L.At, FVector(0.045), 6, 10);
		B.Commit(Bulbs, Section, AzosAssets::Emissive(this, L.Color, L.bStrobe ? 400.0f : 40.0f));
		Bulbs->SetMeshSectionVisible(Section, false);
		++Section;
	}

	// Downwash dust and exhaust heat haze: camera-facing quads, opacity in custom data 0
	UStaticMesh* Plane = AzosAssets::EngineMesh(TEXT("/Engine/BasicShapes/Plane.Plane"));
	UMaterialInstanceDynamic* DustMat = AzosAssets::Effect(this, TEXT("M_AzosDust"));
	UMaterialInstanceDynamic* HazeMat = AzosAssets::Effect(this, TEXT("M_AzosHeatHaze"));
	auto MakeQuads = [&](const TCHAR* Name, UMaterialInstanceDynamic* Mat, int32 Count) -> UInstancedStaticMeshComponent*
	{
		if (Plane == nullptr || Mat == nullptr)
		{
			return nullptr;
		}
		UInstancedStaticMeshComponent* I = NewObject<UInstancedStaticMeshComponent>(this, Name);
		I->SetupAttachment(Ownship);
		I->SetUsingAbsoluteLocation(true);
		I->SetUsingAbsoluteRotation(true);
		I->SetUsingAbsoluteScale(true);
		I->SetStaticMesh(Plane);
		I->SetMaterial(0, Mat);
		I->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		I->SetCastShadow(false);
		I->SetNumCustomDataFloats(1);
		I->RegisterComponent();
		for (int32 K = 0; K < Count; ++K)
		{
			I->AddInstance(FTransform(FRotator::ZeroRotator, FVector::ZeroVector, FVector::ZeroVector), true);
		}
		return I;
	};
	Dust = MakeQuads(TEXT("DownwashDust"), DustMat, MaxPuffs);
	Haze = MakeQuads(TEXT("HeatHaze"), HazeMat, 2);

	Sound = NewObject<UAzosRotorSynth>(this, TEXT("RotorSound"));
	Sound->SetupAttachment(Ownship);
	Sound->RegisterComponent();
	if (bSound)
	{
		Sound->Start();
	}
}

void AAzosHelicopter::SetCockpitView(bool bInCockpit)
{
	bCockpit = bInCockpit;
	if (Fuselage != nullptr)
	{
		Fuselage->SetVisibility(!bInCockpit);
		Glass->SetVisibility(!bInCockpit);
		CockpitFrame->SetVisibility(bInCockpit);
	}
}

void AAzosHelicopter::SetViewer(const FVector& CameraLocation)
{
	Viewer = CameraLocation;
}

void AAzosHelicopter::SetSoundEnabled(bool bEnabled)
{
	bSound = bEnabled;
	if (Sound != nullptr)
	{
		if (bEnabled && !Sound->IsActive())
		{
			Sound->Start();
		}
		else if (!bEnabled)
		{
			Sound->Stop();
		}
	}
}

void AAzosHelicopter::SetWetness(float Wetness)
{
	for (UMaterialInstanceDynamic* M : PaintMaterials)
	{
		if (M != nullptr)
		{
			M->SetScalarParameterValue(TEXT("Wetness"), Wetness);
		}
	}
}

void AAzosHelicopter::ApplyHostState(const FAzosHostState& S, double Now, double GeoidM, double GroundEllipsoidM, float DeltaSeconds)
{
	if (!S.bHaveEntity || S.Entity.State == 0)
	{
		SetActorHiddenInGame(true);
		return;
	}
	SetActorHiddenInGame(false);
	const AzosCigi::FEntity& E = S.Entity;
	const AzosCigi::FRate& R = S.Rate;
	const double Dt = FMath::Clamp(Now - S.EntityTime, 0.0, MaxExtrapolationS);
	const double CosLat = FMath::Max(FMath::Cos(FMath::DegreesToRadians(E.Lat)), 1.0e-6);
	const double Lat = E.Lat + FMath::RadiansToDegrees(R.X * Dt / EarthRadiusM);
	const double Lon = E.Lon + FMath::RadiansToDegrees(R.Y * Dt / (EarthRadiusM * CosLat));
	const double Msl = E.Alt - R.Z * Dt;
	const double Roll = E.Roll + R.Roll * Dt;
	const double Pitch = E.Pitch + R.Pitch * Dt;
	const double Yaw = E.Yaw + R.Yaw * Dt;
	LonLatMsl = FVector(Lon, Lat, Msl);
	HeadingDeg = FMath::Fmod(Yaw + 360.0, 360.0);

	// East-south-up frame: heading 0 (north) is -Y, so the actor's yaw is heading - 90 deg
	GlobeAnchor->MoveToLongitudeLatitudeHeight(FVector(Lon, Lat, Msl + GeoidM));
	GlobeAnchor->SetEastSouthUpRotation(FRotator(Pitch, Yaw - 90.0, Roll).Quaternion());

	if (S.bHaveViewCtrl)
	{
		EyeLocal = FVector(S.ViewCtrl.X, S.ViewCtrl.Y, -S.ViewCtrl.Z) * CmPerM;
	}
	NrPct = S.RotorNrPct;
	ApplyParts(S, Now);
	ApplyLights(S, Now);
	UpdateDust(S, GroundEllipsoidM - GeoidM, DeltaSeconds);
	UpdateHaze(S);

	if (Sound != nullptr && bSound)
	{
		const double DistM = (Viewer - GetActorLocation()).Size() / CmPerM;
		const float Gain = static_cast<float>(SoundFullM / FMath::Max(DistM, SoundFullM));
		const bool bEngine = S.bEngineRunning[0] || S.bEngineRunning[1];
		const float N1 = FMath::Max(S.EngineN1[0], S.EngineN1[1]);
		const bool bPaused = S.SimState != ESimState::Running;
		Sound->SetState(bPaused ? 0.0f : S.RotorNrPct, S.RotorPowerW / McpW, bPaused ? 0.0f : N1, bEngine && !bPaused, Gain);
	}
}

void AAzosHelicopter::ApplyParts(const FAzosHostState& S, double Now)
{
	const double Dt = FMath::Clamp(Now - S.PartTime, 0.0, MaxExtrapolationS);
	const bool bBlur = bHaveDiscMaterial && NrPct > BlurOnPct;
	if (S.bHavePart[PartMrHub])
	{
		// azimuth grows in the direction of rotation (counter-clockwise from above): negative yaw
		const double Az = S.Part[PartMrHub].Yaw + S.MainRotorRateDegS * Dt;
		MainHub->SetRelativeRotation(FRotator(0.0, -FMath::Fmod(Az, 360.0), 0.0));
	}
	for (int32 K = 0; K < MainBlades && K < BladeRoots.Num(); ++K)
	{
		BladeMeshes[K]->SetVisibility(!bBlur);
		if (S.bHavePart[PartMrBlade1 + K])
		{
			const AzosCigi::FArtPart& A = S.Part[PartMrBlade1 + K];
			// pitch = flap (tip up), yaw = lead-lag (lag negative), roll = feathering (leading edge up)
			BladeRoots[K]->SetRelativeRotation(FRotator(A.Pitch, 180.0 - 90.0 * K - A.Yaw, A.Roll));
		}
	}
	if (RotorDisc != nullptr)
	{
		RotorDisc->SetVisibility(bBlur);
		if (bBlur)
		{
			if (UMaterialInstanceDynamic* M = Cast<UMaterialInstanceDynamic>(RotorDisc->GetMaterial(0)))
			{
				M->SetScalarParameterValue(TEXT("Opacity"), static_cast<float>(0.10 + 0.06 * FMath::Clamp((NrPct - BlurOnPct) / 60.0, 0.0, 1.0)));
			}
		}
	}
	if (S.bHavePart[PartSwashplate])
	{
		const AzosCigi::FArtPart& A = S.Part[PartSwashplate];
		Swashplate->SetRelativeLocationAndRotation(SwashRest + FVector(0, 0, -A.Z * CmPerM), FRotator(A.Pitch, 0.0, A.Roll));
	}
	for (int32 K = 0; K < Servos && K < ServoRods.Num(); ++K)
	{
		if (S.bHavePart[PartServoFwd + K])
		{
			ServoRods[K]->SetRelativeLocation(ServoRest[K] + FVector(0, 0, S.Part[PartServoFwd + K].X * CmPerM));
		}
	}
	if (S.bHavePart[PartTrHub])
	{
		const double Az = S.Part[PartTrHub].Yaw + S.TailRotorRateDegS * Dt;
		TailHub->SetRelativeRotation(FQuat(FVector::RightVector, FMath::DegreesToRadians(FMath::Fmod(Az, 360.0))));
	}
	if (S.bHavePart[PartCyclic])
	{
		const AzosCigi::FArtPart& A = S.Part[PartCyclic];
		Cyclic->SetRelativeRotation(FRotator(-A.Pitch, 0.0, A.Roll)); // forward stick tips the top forward
	}
	if (S.bHavePart[PartCollective])
	{
		Collective->SetRelativeRotation(FRotator(S.Part[PartCollective].Pitch, 0.0, 0.0));
	}
	if (S.bHavePart[PartPedals])
	{
		const double X = S.Part[PartPedals].X * CmPerM;
		PedalRight->SetRelativeLocation(PedalRightRest + FVector(X, 0, 0));
		PedalLeft->SetRelativeLocation(PedalLeftRest - FVector(X, 0, 0));
	}
	if (S.bHavePart[PartSkids])
	{
		Skids->SetRelativeLocation(SkidsRest + FVector(0, 0, -S.Part[PartSkids].Z * CmPerM));
	}
	if (S.bHavePart[PartSearchlight])
	{
		const AzosCigi::FArtPart& A = S.Part[PartSearchlight];
		Searchlight->SetRelativeRotation(FRotator(A.Pitch, A.Yaw, 0.0));
	}
}

void AAzosHelicopter::ApplyLights(const FAzosHostState& S, double Now)
{
	const bool bNav = S.bLight[CompNavLights];
	const bool bStrobes = S.bLight[CompStrobes];
	const double Phase = FMath::Fmod(Now, StrobePeriodS);
	const bool bBeacon = bStrobes && Phase < BeaconOnS;
	const bool bWhite = bStrobes && FMath::Abs(Phase - 0.5 * StrobePeriodS) < 0.5 * StrobeOnS;
	for (int32 I = 0; I < NavLights.Num(); ++I)
	{
		NavLights[I]->SetVisibility(bNav);
		Bulbs->SetMeshSectionVisible(I, bNav);
	}
	for (int32 I = 0; I < Strobes.Num(); ++I)
	{
		const bool bOn = (I == 0) ? bBeacon : bWhite;
		Strobes[I]->SetVisibility(bOn);
		Bulbs->SetMeshSectionVisible(NavLights.Num() + I, bOn);
	}
	LandingLight->SetVisibility(S.bLight[CompLandingLight]);
	SearchlightBeam->SetVisibility(S.bLight[CompSearchlight]);
}

void AAzosHelicopter::UpdateDust(const FAzosHostState& S, double GroundMslM, float DeltaSeconds)
{
	if (Dust == nullptr)
	{
		return;
	}
	ACesiumGeoreference* Georef = GlobeAnchor->ResolveGeoreference();
	const double HubAglM = LonLatMsl.Z + HubHeightM - GroundMslM;
	double Intensity = 0.0;
	if (Georef != nullptr && FMath::IsFinite(GroundMslM) && S.SimState == ESimState::Running)
	{
		Intensity = FMath::Clamp(1.0 - HubAglM / DustHeightM, 0.0, 1.0) * FMath::Clamp((NrPct - DustNrOnPct) / 40.0, 0.0, 1.0);
	}
	const float Dt = FMath::Min(DeltaSeconds, 0.1f);
	if (Intensity > 0.0 && Georef != nullptr)
	{
		const double GroundEll = GroundMslM + (GlobeAnchor->GetHeight(ECesiumHeightReference::Ellipsoid) - LonLatMsl.Z);
		const FVector Ground = Georef->TransformLongitudeLatitudeHeightPositionToUnreal(FVector(LonLatMsl.X, LonLatMsl.Y, GroundEll));
		const FMatrix Esu = Georef->ComputeEastSouthUpToUnrealTransformation(Ground);
		const FVector East = Esu.TransformVector(FVector(1, 0, 0)).GetSafeNormal();
		const FVector South = Esu.TransformVector(FVector(0, 1, 0)).GetSafeNormal();
		const FVector Up = Esu.TransformVector(FVector(0, 0, 1)).GetSafeNormal();
		DustSpawnDebt += static_cast<float>(DustSpawnPerS * Intensity * Dt);
		while (DustSpawnDebt >= 1.0f && Puffs.Num() < MaxPuffs)
		{
			DustSpawnDebt -= 1.0f;
			const double A = FMath::FRandRange(0.0, 2.0 * PI);
			const FVector Radial = East * FMath::Cos(A) + South * FMath::Sin(A);
			FPuff P;
			P.Location = Ground + Radial * (RotorRadiusM * FMath::FRandRange(0.6, 1.3) * CmPerM) + Up * 50.0;
			P.Velocity = (Radial * FMath::FRandRange(6.0, 10.0) * Intensity + Up * 0.6) * CmPerM;
			P.Life = FMath::FRandRange(2.0f, 3.0f);
			P.Size0 = FMath::FRandRange(2.0f, 3.5f);
			Puffs.Add(P);
		}
		DustSpawnDebt = FMath::Min(DustSpawnDebt, 1.0f);
	}
	for (int32 I = Puffs.Num() - 1; I >= 0; --I)
	{
		FPuff& P = Puffs[I];
		P.Age += Dt;
		P.Location += P.Velocity * Dt;
		P.Velocity *= FMath::Max(0.0f, 1.0f - 0.6f * Dt);
		if (P.Age >= P.Life)
		{
			Puffs.RemoveAtSwap(I);
		}
	}
	for (int32 I = 0; I < MaxPuffs; ++I)
	{
		if (I < Puffs.Num())
		{
			const FPuff& P = Puffs[I];
			const float T = P.Age / P.Life;
			const FRotator Face = FRotationMatrix::MakeFromZ(Viewer - P.Location).Rotator();
			const float Size = P.Size0 * (1.0f + 1.5f * T);
			Dust->UpdateInstanceTransform(I, FTransform(Face, P.Location, FVector(Size)), true, false, true);
			Dust->SetCustomDataValue(I, 0, (1.0f - T) * FMath::Min(1.0f, 4.0f * T), false);
		}
		else
		{
			Dust->UpdateInstanceTransform(I, FTransform(FRotator::ZeroRotator, FVector::ZeroVector, FVector::ZeroVector), true, false, true);
		}
	}
	Dust->MarkRenderStateDirty();
}

void AAzosHelicopter::UpdateHaze(const FAzosHostState& S)
{
	if (Haze == nullptr)
	{
		return;
	}
	const FTransform& T = GetActorTransform();
	for (int32 K = 0; K < 2; ++K)
	{
		const bool bOn = S.bEngineRunning[K] && !IsHidden();
		const FVector At = T.TransformPosition(Cm(-2.3, K == 0 ? -0.65 : 0.65, 1.35));
		const FRotator Face = FRotationMatrix::MakeFromZ(Viewer - At).Rotator();
		Haze->UpdateInstanceTransform(K, FTransform(Face, At, FVector(bOn ? 1.2 : 0.0)), true, false, true);
		Haze->SetCustomDataValue(K, 0, FMath::Clamp(S.EngineN1[K] / 100.0f, 0.0f, 1.0f), false);
	}
	Haze->MarkRenderStateDirty();
}
