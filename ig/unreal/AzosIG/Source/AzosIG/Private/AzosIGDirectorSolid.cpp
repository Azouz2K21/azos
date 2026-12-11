// Solid scenery, start check, fallback ground and crash of the image generator: the part of
// AAzosIGDirector that keeps the aircraft out of what is drawn. See AzosIGDirector.h and
// docs/icd/cigi-ig.md ("Solid scenery", "Start check", "Crash screen").
#include "AzosIGDirector.h"

#include "AzosHelicopter.h"
#include "AzosIG.h"
#include "CanvasItem.h"
#include "Cesium3DTileset.h"
#include "CesiumCamera.h"
#include "CesiumCameraManager.h"
#include "CesiumGeoreference.h"
#include "Components/AudioComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "Engine/HitResult.h"
#include "Engine/World.h"
#include "HAL/PlatformTime.h"
#include "Kismet/GameplayStatics.h"
#include "Math/RandomStream.h"
#include "Sound/SoundWaveProcedural.h"

#include <limits>

namespace
{
	using namespace AzosIG;

	constexpr double HostSilentS = 1.0;
	constexpr double MetresPerDegree = 111195.0;  // of latitude, on the mean Earth sphere

	// Cesium cameras at the ownship: four level ones round the compass and one straight down, each
	// 90 degrees wide, so that the tiles in every direction are selected (and with that solid)
	constexpr int32 CollisionCameraCount = 5;
	constexpr double CollisionCameraFovDeg = 90.0;

	// Hull contacts: between two frames the hull is traced every SubStepM of its way (at most
	// MaxSubSteps times); a jump of more than JumpM is a new start, not a way
	constexpr double SubStepM = 1.0;
	constexpr int32 MaxSubSteps = 4;
	constexpr double JumpM = 50.0;

	// Start check
	constexpr double CheckMinS = 1.0;        // the scenery at a new place has this long to start loading
	constexpr double CheckSettleS = 0.5;     // loaded for this long: checked
	constexpr double CheckMaxS = 40.0;       // no terrain under the spot by then: answered "not checked"
	constexpr double SlowLoadS = 8.0;        // after this long a world that is nearly loaded will do
	constexpr float SlowLoadPct = 90.0f;     // (a tile that fails to load keeps the progress under 100 %)
	constexpr double LoadMaxS = 25.0;        // after this long the check is made on what is loaded (the tiles
	                                         // nearest the aircraft load first; far ones may take a minute)
	constexpr double FrameMaxS = 0.1;        // a frame that hangs (the engine starting up) counts as this long
	constexpr double CheckStandS = 6.0;      // a start on the ground: the simulator has this long to stand the aircraft on the drawn surface
	constexpr double StandTolM = 1.5;
	constexpr double AirStartM = 5.0;        // skids higher than this above the terrain: a start in the air
	constexpr double DiscMarginM = 3.0;      // nothing of a building within the rotor disc and this margin
	constexpr double DiscClearUpM = 6.0;     // from the ground to this far above the skids (the rotor is 3.1 m up)
	constexpr double GroundSkipM = 0.4;      // (not the lowest part: kerbs, the terrain's own roughness)
	constexpr double EvenTolM = 1.2;         // the ground under the disc edge within this of the spot's
	constexpr int32 RingPoints = 8;
	constexpr double RoofProbeM = 400.0;     // a roof overhead is looked for this far up
	constexpr double AirClearM = 3.0;        // a start in the air: the skids this far above the terrain
	constexpr double SearchStepM = 12.0;     // the search for a clear spot: rings this far apart
	constexpr double SearchMaxM = 360.0;
	constexpr double CoverGraceS = 0.25;     // the cover stays this long after its reason has gone
	constexpr double MovedNoteS = 9.0;

	// Fallback ground
	constexpr double NoGroundS = 1.0;        // no terrain under the ownship for this long: the flat ground
	constexpr double GroundBackS = 0.5;

	// Crash
	constexpr double CrashScreenDelayS = 0.7; // the jolt and the flash are seen first
	constexpr double JoltS = 0.45;
	constexpr double JoltDeg = 2.2;
	constexpr double JoltHz = 14.0;
	constexpr double FlashS = 0.6;
	constexpr int32 ImpactRate = 22050;
	constexpr double ImpactS = 1.3;

	// Texts over the picture, sizes at a 1080-pixel-high window
	constexpr float BaseHeightPx = 1080.0f;
	constexpr float MinScale = 0.6f;
	constexpr float CoverTitlePx = 40.0f;
	constexpr float CoverTextPx = 18.0f;
	constexpr float NotePx = 20.0f;
	constexpr double FirstHintS = 8.0;       // "OPTIONS / Esc: menu and help" after the first picture
	const FLinearColor CoverColor(0.012f, 0.016f, 0.022f, 1.0f);
	const FLinearColor CoverTitle(0.92f, 0.93f, 0.90f);
	const FLinearColor CoverText(0.60f, 0.63f, 0.66f);
	const FLinearColor NoteBack(0.02f, 0.03f, 0.04f, 0.78f);
	const FLinearColor NoteText(1.0f, 0.86f, 0.45f);
	constexpr float BannerY = 0.06f;         // the paused / other simulator banner, fraction of the height
	const FLinearColor BannerBack(0.24f, 0.17f, 0.0f, 0.86f);

	struct FLocalFrame
	{
		FVector East;
		FVector North;
		FVector Up;
		FQuat Rotation; // of the east-south-up frame
	};

	FLocalFrame FrameAt(const ACesiumGeoreference* Georeference, const FVector& At)
	{
		const FMatrix Esu = Georeference->ComputeEastSouthUpToUnrealTransformation(At);
		FLocalFrame F;
		F.East = Esu.TransformVector(FVector(1, 0, 0)).GetSafeNormal();
		F.North = -Esu.TransformVector(FVector(0, 1, 0)).GetSafeNormal();
		F.Up = Esu.TransformVector(FVector(0, 0, 1)).GetSafeNormal();
		F.Rotation = Esu.ToQuat();
		return F;
	}

	/** Text of a pixel height centred on X; returns its height. */
	float CentredText(UCanvas* C, UFont* Font, const FString& S, float X, float Y, float HeightPx, const FLinearColor& Color)
	{
		const float Scale = HeightPx / FMath::Max(1.0f, static_cast<float>(Font->GetMaxCharHeight()));
		float W = 0.0f;
		float H = 0.0f;
		C->TextSize(Font, S, W, H, Scale, Scale);
		FCanvasTextItem Item(FVector2D(X - W * 0.5f, Y), FText::FromString(S), Font, Color);
		Item.Scale = FVector2D(Scale, Scale);
		Item.EnableShadow(FLinearColor(0.0f, 0.0f, 0.0f, 0.6f));
		C->DrawItem(Item);
		return H;
	}

	float TextWidth(UCanvas* C, UFont* Font, const FString& S, float HeightPx)
	{
		const float Scale = HeightPx / FMath::Max(1.0f, static_cast<float>(Font->GetMaxCharHeight()));
		float W = 0.0f;
		float H = 0.0f;
		C->TextSize(Font, S, W, H, Scale, Scale);
		return W;
	}
}

bool AAzosIGDirector::HostLive(double Now) const
{
	return Link.HasHost() && Now - Link.GetLastMessageTime() < HostSilentS;
}

bool AAzosIGDirector::IsSolid() const
{
	// the Cesium world's terrain and buildings have physics meshes; the Google tiles and the flat
	// ground have none
	return bSceneryCollision && WorldKind == EWorldKind::Cesium && Tileset != nullptr && Georeference != nullptr;
}

// ---- tiles round the ownship ----------------------------------------------------------------------

void AAzosIGDirector::UpdateCollisionCameras()
{
	if (!IsSolid() || CollisionViewPixels <= 0 || Ownship == nullptr || Ownship->IsHidden())
	{
		RemoveCollisionCameras();
		return;
	}
	ACesiumCameraManager* Manager = ACesiumCameraManager::GetDefaultCameraManager(this);
	if (Manager == nullptr)
	{
		return;
	}
	// Cesium shows, and makes solid, only the tiles its cameras select: without these the buildings
	// beside and behind a cockpit view, and the ground under a view from the tower, would be air
	const FVector At = Ownship->GetActorLocation();
	const FLocalFrame F = FrameAt(Georeference, At);
	const FVector Looks[CollisionCameraCount] = { F.North, F.East, -F.North, -F.East, -F.Up };
	const FVector2D Size(CollisionViewPixels, CollisionViewPixels);
	for (int32 K = 0; K < CollisionCameraCount; ++K)
	{
		const FRotator Rotation = FRotationMatrix::MakeFromXZ(Looks[K], K + 1 < CollisionCameraCount ? F.Up : F.North).Rotator();
		const FCesiumCamera Camera(Size, At, Rotation, CollisionCameraFovDeg);
		if (CollisionCameras.IsValidIndex(K))
		{
			Manager->UpdateCamera(CollisionCameras[K], Camera);
		}
		else
		{
			CollisionCameras.Add(Manager->AddCamera(Camera));
			if (K + 1 == CollisionCameraCount)
			{
				UE_LOG(LogAzosIG, Display, TEXT("Solid scenery: %d Cesium cameras of %d pixels at the ownship keep the tiles round it loaded and solid"),
					CollisionCameraCount, CollisionViewPixels);
			}
		}
	}
}

void AAzosIGDirector::RemoveCollisionCameras()
{
	if (CollisionCameras.Num() == 0)
	{
		return;
	}
	const UWorld* World = GetWorld();
	if (World != nullptr && !World->bIsTearingDown)
	{
		if (ACesiumCameraManager* Manager = ACesiumCameraManager::GetDefaultCameraManager(this))
		{
			for (const int32 Id : CollisionCameras)
			{
				Manager->RemoveCamera(Id);
			}
		}
	}
	CollisionCameras.Reset();
}

// ---- contacts of the hull -------------------------------------------------------------------------

uint32 AAzosIGDirector::SegmentHit(const FVector& A, const FVector& B, uint32 Mask, float& OutDistanceM) const
{
	const bool bTerrain = (Mask & AzosScene::MaterialTerrain) != 0u && FPlatformTime::Seconds() >= TestHoleUntil;
	const bool bBuildings = (Mask & AzosScene::MaterialBuilding) != 0u && Buildings != nullptr;
	if (!bTerrain && !bBuildings)
	{
		return 0u;
	}
	FCollisionQueryParams Query(SCENE_QUERY_STAT(AzosHull), false);
	Query.AddIgnoredActor(this);
	if (Ownship != nullptr)
	{
		Query.AddIgnoredActor(Ownship);
	}
	if (!bTerrain)
	{
		Query.AddIgnoredActor(Tileset);
	}
	if (!bBuildings && Buildings != nullptr)
	{
		Query.AddIgnoredActor(Buildings);
	}
	uint32 Best = 0u;
	// both ways: a surface is found from its front side
	for (int32 Way = 0; Way < 2 && Best != AzosScene::MaterialBuilding; ++Way)
	{
		FHitResult Hit;
		if (!GetWorld()->LineTraceSingleByChannel(Hit, Way == 0 ? A : B, Way == 0 ? B : A, ECC_Visibility, Query))
		{
			continue;
		}
		const AActor* Actor = Hit.GetActor();
		const uint32 Material = (Buildings != nullptr && Actor == Buildings) ? AzosScene::MaterialBuilding
								: (Actor == Tileset ? AzosScene::MaterialTerrain : 0u);
		if (Material != 0u && (Best == 0u || Material == AzosScene::MaterialBuilding))
		{
			Best = Material;
			OutDistanceM = static_cast<float>((Hit.ImpactPoint - A).Size() / CmPerM);
		}
	}
	return Best;
}

void AAzosIGDirector::UpdateContacts(double Now)
{
	bContact = false;
	// (not while the tiles where the aircraft is are still coarse: the first picture, or after a jump)
	const bool bAsked = IsSolid() && Ownship != nullptr && !Ownship->IsHidden() && HostLive(Now) && Host.bHaveEntity &&
		Host.Entity.Collision && Host.HullCount > 0 && !bFirstLoad && !bHotHold;
	if (!bAsked)
	{
		bHavePrevPose = false;
		ContactFilter.Reset();
		return;
	}
	const FTransform Pose = Ownship->GetActorTransform();
	if (Host.SimState != ESimState::Running)
	{
		// paused or crashed: nothing moves, nothing new to report
		PrevPose = Pose;
		bHavePrevPose = true;
		ContactFilter.Reset();
		return;
	}
	const double MovedM = bHavePrevPose ? FVector::Dist(Pose.GetLocation(), PrevPose.GetLocation()) / CmPerM : 0.0;
	const int32 Steps = (!bHavePrevPose || MovedM > JumpM) ? 1 : FMath::Clamp(FMath::CeilToInt32(MovedM / SubStepM), 1, MaxSubSteps);
	uint32 Material = 0u;
	uint8 Segment = 0;
	float Distance = 0.0f;
	for (int32 Step = 1; Step <= Steps && Material != AzosScene::MaterialBuilding; ++Step)
	{
		FTransform At = Pose;
		if (Step < Steps)
		{
			At.Blend(PrevPose, Pose, static_cast<float>(Step) / Steps);
		}
		for (int32 K = 0; K < Host.HullCount && Material != AzosScene::MaterialBuilding; ++K)
		{
			const AzosScene::FHullSegment& S = Host.Hull[K];
			if (!S.bEnabled)
			{
				continue;
			}
			float D = 0.0f;
			const uint32 Hit = SegmentHit(At.TransformPosition(FVector(S.A[0], S.A[1], S.A[2]) * CmPerM),
				At.TransformPosition(FVector(S.B[0], S.B[1], S.B[2]) * CmPerM), S.Mask, D);
			if (Hit != 0u && (Material == 0u || Hit == AzosScene::MaterialBuilding))
			{
				Material = Hit;
				Segment = static_cast<uint8>(K);
				Distance = D;
			}
		}
	}
	PrevPose = Pose;
	bHavePrevPose = true;
	ContactFrames += Material != 0u ? 1 : 0;
	if (Buildings != nullptr)
	{
		// for the log: a roof straight above the aircraft means it is inside a building or under a
		// canopy; many such frames without a contact would be a wall that was flown through
		FCollisionQueryParams Query(SCENE_QUERY_STAT(AzosRoof), false);
		Query.AddIgnoredActor(this);
		Query.AddIgnoredActor(Ownship);
		Query.AddIgnoredActor(Tileset);
		const FVector At = Pose.GetLocation();
		const FVector Up = FrameAt(Georeference, At).Up;
		FHitResult Hit;
		if (GetWorld()->LineTraceSingleByChannel(Hit, At + Up * RoofProbeM * CmPerM, At, ECC_Visibility, Query) && Hit.GetActor() == Buildings)
		{
			++StatsUnderRoof;
		}
	}
	if (ContactFilter.Step(Material))
	{
		// seen in two frames in a row: the simulator decides what it means
		bContact = true;
		Contact = {};
		Contact.Entity = OwnshipId;
		Contact.Segment = Segment;
		Contact.EntityHit = false;
		Contact.Material = Material;
		Contact.Distance = Distance;
		if (ContactsReported == 0 || (ContactsReported % 600) == 0)
		{
			UE_LOG(LogAzosIG, Display, TEXT("Solid scenery: hull segment %d touches %s (%.1f m along it); reported to the simulator"), static_cast<int32>(Segment),
				Material == AzosScene::MaterialBuilding ? TEXT("a building") : TEXT("the terrain"), Distance);
		}
		++ContactsReported;
	}
}

// ---- start check ----------------------------------------------------------------------------------

bool AAzosIGDirector::SpotClear(double Lat, double Lon, double SkidsMslM, AzosScene::ESpotWhy& Why, bool& bKnown) const
{
	using AzosScene::ESpotWhy;
	Why = ESpotWhy::None;
	bKnown = false;
	double GroundEll = 0.0;
	if (!IsSolid() || !TraceGround(Lat, Lon, GroundEll))
	{
		return false; // no terrain loaded there: not known
	}
	bKnown = true;
	const bool bAir = FMath::IsFinite(SkidsMslM);
	const double BaseEll = bAir ? SkidsMslM + Geoid() : GroundEll; // the bottom of the skids
	if (bAir && BaseEll < GroundEll + AirClearM)
	{
		Why = ESpotWhy::Below;
		return false;
	}
	const FVector Base = Georeference->TransformLongitudeLatitudeHeightPositionToUnreal(FVector(Lon, Lat, BaseEll));
	const FLocalFrame F = FrameAt(Georeference, Base);
	UWorld* World = GetWorld();
	if (Buildings != nullptr)
	{
		FCollisionQueryParams Query(SCENE_QUERY_STAT(AzosSpot), false);
		Query.AddIgnoredActor(this);
		Query.AddIgnoredActor(Tileset);
		if (Ownship != nullptr)
		{
			Query.AddIgnoredActor(Ownship);
		}
		// a roof overhead, or the spot inside a building: any building surface straight above it
		const FVector Top = Base + F.Up * RoofProbeM * CmPerM;
		FHitResult Hit;
		if ((World->LineTraceSingleByChannel(Hit, Top, Base, ECC_Visibility, Query) && Hit.GetActor() == Buildings) ||
			(World->LineTraceSingleByChannel(Hit, Base, Top, ECC_Visibility, Query) && Hit.GetActor() == Buildings))
		{
			Why = ESpotWhy::Inside;
			return false;
		}
		// nothing of a building within the rotor disc and its margin, from just above the ground to
		// above the rotor
		const double Half = RotorRadiusM + DiscMarginM;
		const double HalfUp = 0.5 * (DiscClearUpM - GroundSkipM);
		const FVector Centre = Base + F.Up * (GroundSkipM + HalfUp) * CmPerM;
		if (World->OverlapBlockingTestByChannel(Centre, F.Rotation, ECC_Visibility, FCollisionShape::MakeBox(FVector(Half, Half, HalfUp) * CmPerM), Query))
		{
			Why = ESpotWhy::Near;
			return false;
		}
	}
	// the ground under the disc edge: even (a start on the ground), or under the skids (in the air)
	const double CosLat = FMath::Max(FMath::Cos(FMath::DegreesToRadians(Lat)), 1.0e-6);
	for (int32 K = 0; K < RingPoints; ++K)
	{
		const double A = 2.0 * PI * K / RingPoints;
		double H = 0.0;
		if (!TraceGround(Lat + RotorRadiusM * FMath::Cos(A) / MetresPerDegree, Lon + RotorRadiusM * FMath::Sin(A) / (MetresPerDegree * CosLat), H))
		{
			bKnown = false;
			return false;
		}
		if (bAir ? (BaseEll < H + AirClearM) : (FMath::Abs(H - GroundEll) > EvenTolM))
		{
			Why = bAir ? ESpotWhy::Below : ESpotWhy::Uneven;
			return false;
		}
	}
	return true;
}

bool AAzosIGDirector::FindClearSpot(double Lat, double Lon, double SkidsMslM, double& NorthM, double& EastM) const
{
	const double CosLat = FMath::Max(FMath::Cos(FMath::DegreesToRadians(Lat)), 1.0e-6);
	for (int32 I = 0; AzosScene::SearchPlace(I, SearchStepM, SearchMaxM, NorthM, EastM); ++I)
	{
		AzosScene::ESpotWhy Why;
		bool bKnown = false;
		if (SpotClear(Lat + NorthM / MetresPerDegree, Lon + EastM / (MetresPerDegree * CosLat), SkidsMslM, Why, bKnown) && bKnown)
		{
			return true;
		}
	}
	NorthM = 0.0;
	EastM = 0.0;
	return false;
}

AzosCigi::FEvent AAzosIGDirector::SpotEvent() const
{
	return AzosScene::EncodeSpot(Spot);
}

void AAzosIGDirector::UpdateStartCheck(double Now)
{
	using AzosScene::ESpotResult;
	const bool bLive = HostLive(Now);
	const bool bDatum = Tileset == nullptr || Host.bGeoidKnown || bDatumKnown;
	const float Pct = TilesLoadedPct();
	const double Frame = FMath::Clamp(Now - LastCheckTick, 0.0, FrameMaxS);
	LastCheckTick = Now;
	const double Waiting = bChecking ? Now - CheckSince : FirstLoadS;
	// loaded: all of it; or nearly all after a while; or, after LoadMaxS, what there is (the terrain
	// answers are held back the same way after a jump: bHotHold)
	const bool bLoaded = bDatum && !bHotHold && (Pct >= 100.0f || (Pct >= SlowLoadPct && Waiting >= SlowLoadS) || Waiting >= LoadMaxS);

	// the first picture of a simulator waits for the scenery where the aircraft is
	if (!bLive)
	{
		bFirstLoad = true;
		FirstLoadSince = -1.0;
		FirstLoadS = 0.0;
		bChecking = false;
	}
	else if (bFirstLoad)
	{
		FirstLoadSince = FirstLoadSince < 0.0 ? Now : FirstLoadSince;
		FirstLoadS += Frame;
		if ((bLoaded && FirstLoadS >= CheckMinS) || FirstLoadS > LoadMaxS + CheckMinS)
		{
			bFirstLoad = false;
		}
	}

	// a check the simulator asks for (every start; an IG that comes with the aircraft on the ground)
	if (bLive && Host.bHaveSim && Host.Sim.CheckSerial != CheckSerialSeen)
	{
		CheckSerialSeen = Host.Sim.CheckSerial;
		bChecking = Host.Sim.bCheckPending && IsSolid();
		CheckSince = Now;
		CheckLoadedSince = -1.0;
		Spot = {};
		Spot.Serial = CheckSerialSeen;
		if (bChecking)
		{
			UE_LOG(LogAzosIG, Display, TEXT("Start check %u: loading the scenery at the start spot"), CheckSerialSeen);
		}
	}
	if (bChecking && !Host.Sim.bCheckPending && Now - CheckSince > CheckMinS)
	{
		bChecking = false; // the simulator has gone on (it has the answer, or gave up)
	}
	if (bChecking && Spot.Result == ESpotResult::Checking && Ownship != nullptr && Host.bHaveEntity && !Ownship->IsHidden())
	{
		const double Waited = Now - CheckSince;
		CheckLoadedSince = bLoaded ? (CheckLoadedSince < 0.0 ? Now : CheckLoadedSince) : -1.0;
		if (bLoaded && Waited >= CheckMinS && Now - CheckLoadedSince >= CheckSettleS)
		{
			const FVector P = Ownship->GetLonLatMsl();
			const double SkidsMsl = P.Z + SkidHeightM;
			double GroundEll = 0.0;
			const bool bGround = TraceGround(P.Y, P.X, GroundEll);
			const double AboveM = SkidsMsl + Geoid() - GroundEll;
			const bool bAir = bGround && !Host.Sim.bOnGround && AboveM > AirStartM;
			if (bGround && !bAir && FMath::Abs(AboveM) > StandTolM && Now - CheckLoadedSince < CheckStandS)
			{
				// a start on the ground: the simulator first stands the aircraft on the drawn surface
			}
			else
			{
				AzosScene::ESpotWhy Why = AzosScene::ESpotWhy::None;
				bool bKnown = false;
				const double Air = bAir ? SkidsMsl : std::numeric_limits<double>::quiet_NaN();
				const bool bClear = SpotClear(P.Y, P.X, Air, Why, bKnown);
				if (bKnown && bClear)
				{
					Spot.Result = ESpotResult::Clear;
					UE_LOG(LogAzosIG, Display, TEXT("Start check %u: clear after %.1f s (%s, skids %.2f m above the drawn terrain, tiles %.0f %% loaded)"), CheckSerialSeen,
						Waited, bAir ? TEXT("in the air") : TEXT("on the ground"), AboveM, Pct);
				}
				else if (bKnown)
				{
					double North = 0.0;
					double East = 0.0;
					const double T0 = FPlatformTime::Seconds();
					Spot.Why = Why;
					if (FindClearSpot(P.Y, P.X, Air, North, East))
					{
						Spot.Result = ESpotResult::Move;
						Spot.NorthM = static_cast<float>(North);
						Spot.EastM = static_cast<float>(East);
						bMovedNoteDue = true;
						MovedWhy = Why;
						UE_LOG(LogAzosIG, Display, TEXT("Start check %u: the spot is %s; the nearest clear spot is %.0f m away (%.0f m north, %.0f m east; found in %.0f ms)"),
							CheckSerialSeen, ANSI_TO_TCHAR(AzosScene::SpotWhyText(Why)), FMath::Sqrt(North * North + East * East), North, East,
							(FPlatformTime::Seconds() - T0) * 1000.0);
					}
					else
					{
						Spot.Result = ESpotResult::NoneFound;
						UE_LOG(LogAzosIG, Warning, TEXT("Start check %u: the spot is %s and there is no clear spot within %.0f m"), CheckSerialSeen,
							ANSI_TO_TCHAR(AzosScene::SpotWhyText(Why)), SearchMaxM);
					}
				}
			}
		}
		if (Spot.Result == ESpotResult::Checking && Waited > CheckMaxS)
		{
			Spot.Result = ESpotResult::NotChecked;
			UE_LOG(LogAzosIG, Warning, TEXT("Start check %u: the scenery did not load within %.0f s (tiles %.0f %% loaded): not checked"), CheckSerialSeen, CheckMaxS,
				TilesLoadedPct());
		}
	}

	// the cover over the picture while any of this goes on
	const bool bWant = bLive && Tileset != nullptr && (bChecking || (Host.bHaveSim && Host.Sim.bCheckPending && IsSolid()) || bHotHold || bFirstLoad);
	if (bWant)
	{
		if (!bCover)
		{
			bCover = true;
			CoverSince = Now;
		}
		CoverUntil = Now + CoverGraceS;
	}
	else if (bCover && (Now >= CoverUntil || !bLive))
	{
		bCover = false;
		UE_LOG(LogAzosIG, Display, TEXT("Scenery loaded: the picture is shown after %.1f s (tiles %.0f %% loaded)"), Now - CoverSince, TilesLoadedPct());
		if (!bHintShown)
		{
			// the first picture: where the menu and the help are (after a note of this start, such
			// as the moved start spot: one note at a time)
			bHintShown = true;
			bHintDue = true;
		}
		if (bMovedNoteDue && Host.bHaveSim && Host.Sim.bStartMoved)
		{
			ShowNote(FString::Printf(TEXT("The start spot was not clear (%s): the aircraft was moved %.0f m to the nearest clear spot"),
						 ANSI_TO_TCHAR(AzosScene::SpotWhyText(MovedWhy == AzosScene::ESpotWhy::None ? AzosScene::ESpotWhy::Inside : MovedWhy)),
						 Host.Sim.StartMovedM), Now, MovedNoteS);
		}
		bMovedNoteDue = false;
	}
	if (bHintDue && !bCover && Now >= NoteUntil)
	{
		bHintDue = false;
		ShowNote(TEXT("OPTIONS / Esc: menu and help"), Now, FirstHintS);
	}
}

// ---- where no terrain is loaded -------------------------------------------------------------------

double AAzosIGDirector::FlatGroundMslM() const
{
	return bFallbackGround ? Host.Sim.SimGroundMslM : Host.OriginElevM;
}

void AAzosIGDirector::UpdateFallbackGround(double Now)
{
	const bool bCan = IsSolid() && Ownship != nullptr && !Ownship->IsHidden() && HostLive(Now) && Host.bHaveEntity && Host.bHaveSim &&
		Host.Sim.bHaveSimGround && (Host.bGeoidKnown || bDatumKnown) && !bCover;
	if (!bCan)
	{
		NoGroundSince = -1.0;
		if (bFallbackGround)
		{
			bFallbackGround = false;
			if (Tileset != nullptr)
			{
				FlatGround->SetVisibility(false); // (without a tileset the flat ground is the world)
			}
		}
		return;
	}
	const FVector P = Ownship->GetLonLatMsl();
	double GroundEll = 0.0;
	if (TraceGround(P.Y, P.X, GroundEll))
	{
		NoGroundSince = -1.0;
		if (bFallbackGround && GroundBackSince < 0.0)
		{
			GroundBackSince = Now;
		}
		if (bFallbackGround && Now - GroundBackSince >= GroundBackS)
		{
			bFallbackGround = false;
			GroundBackSince = -1.0;
			FlatGround->SetVisibility(false);
			UE_LOG(LogAzosIG, Display, TEXT("Ground: the terrain under the ownship is loaded again"));
		}
		return;
	}
	GroundBackSince = -1.0;
	NoGroundSince = NoGroundSince < 0.0 ? Now : NoGroundSince;
	if (!bFallbackGround && Now - NoGroundSince >= NoGroundS)
	{
		// a hole in the world (a tile that failed to load, a network fault): the simulator flies on its
		// own ground there, and that is drawn, so that what is seen is still what is hit
		bFallbackGround = true;
		EnableFlatGround();
		UE_LOG(LogAzosIG, Warning, TEXT("Ground: no terrain loaded under the ownship for %.1f s (tiles %.0f %% loaded): flat ground at the simulator's height, %.1f m MSL"),
			NoGroundS, TilesLoadedPct(), Host.Sim.SimGroundMslM);
	}
}

// ---- crash ----------------------------------------------------------------------------------------

void AAzosIGDirector::UpdateCrash(double Now)
{
	const bool bLive = HostLive(Now);
	const bool bNow = bLive && Host.SimState == ESimState::Crashed;
	if (bNow && !bCrashed)
	{
		bCrashed = true;
		bCrashScreen = false;
		// a crash seen happening has its sound and its jolt; one found at connect only its screen
		const bool bSeen = CrashAt > -1.5;
		CrashAt = bSeen ? Now : Now - CrashScreenDelayS - JoltS;
		if (bSeen)
		{
			PlayImpact();
		}
		UE_LOG(LogAzosIG, Display, TEXT("Crash reported by the simulator%s"), bSeen ? TEXT("") : TEXT(" (already crashed when it connected)"));
	}
	else if (!bNow && bCrashed)
	{
		bCrashed = false;
		bCrashScreen = false;
		const bool bWasOpen = Menu.IsOpen();
		Menu.EndCrash();
		if (bWasOpen && !Menu.IsOpen())
		{
			MenuInputMode(false);
		}
		Host.Crash.Clear();
		UE_LOG(LogAzosIG, Display, TEXT("Crash over (the simulator has started again): the crash screen closes"));
	}
	if (!bCrashed)
	{
		// -2: no simulator yet (a crash found at connect is not seen happening); -1: flying
		CrashAt = bLive ? -1.0 : -2.0;
	}
	if (bCrashed && !bCrashScreen && Now - CrashAt >= CrashScreenDelayS)
	{
		bCrashScreen = true;
		if (!Menu.IsOpen())
		{
			// (a simulator older than this IG does not know the "fly again" requests, and says so by
			// not sending its ground height)
			Menu.OpenCrash(Host.bHaveSim && Host.Sim.bHaveSimGround);
			MenuInputMode(true);
		}
		const FAzosMenuModel M = MenuModel();
		UE_LOG(LogAzosIG, Display, TEXT("Crash screen: %s: %s"), M.bCollision ? TEXT("COLLISION") : TEXT("CRASHED"), *M.CrashReason);
	}
	if (ImpactSounds.Num() > 0 && (!bCrashed || Now - CrashAt > ImpactS + 0.3))
	{
		// (a procedural sound plays silence after its data: stopped when it is over)
		for (UAudioComponent* A : ImpactSounds)
		{
			if (IsValid(A))
			{
				A->Stop();
			}
		}
		ImpactSounds.Reset();
	}
}

void AAzosIGDirector::PlayImpact()
{
	if (!bAudio || Volume <= 0.0f || GetWorld() == nullptr)
	{
		return;
	}
	// a low thud that falls in pitch, the crunch of the airframe (low-passed noise) and a short crack
	const int32 Samples = FMath::RoundToInt32(ImpactRate * ImpactS);
	TArray<uint8> Pcm;
	Pcm.SetNumUninitialized(Samples * 2);
	FRandomStream Random(20261201);
	double Low = 0.0;
	double Phase = 0.0;
	for (int32 I = 0; I < Samples; ++I)
	{
		const double T = static_cast<double>(I) / ImpactRate;
		Phase += 2.0 * PI * (48.0 + 70.0 * FMath::Exp(-T / 0.06)) / ImpactRate;
		const double White = Random.FRandRange(-1.0f, 1.0f);
		Low += 0.16 * (White - Low);
		const double Thud = FMath::Sin(Phase) * FMath::Exp(-T / 0.20);
		const double Crunch = Low * (2.4 * FMath::Exp(-T / 0.28) + 1.2 * FMath::Exp(-FMath::Square(T - 0.22) / 0.004));
		const double Crack = White * 0.5 * FMath::Exp(-T / 0.025);
		const double S = FMath::Clamp(0.85 * Thud + 0.75 * Crunch + Crack, -1.0, 1.0) * FMath::Min(1.0, (ImpactS - T) / 0.1);
		const int16 V = static_cast<int16>(S * 30000.0);
		Pcm[2 * I] = static_cast<uint8>(V & 0xFF);
		Pcm[2 * I + 1] = static_cast<uint8>((V >> 8) & 0xFF);
	}
	USoundWaveProcedural* Wave = NewObject<USoundWaveProcedural>(this);
	Wave->SetSampleRate(static_cast<uint32>(ImpactRate));
	Wave->NumChannels = 1;
	Wave->Duration = static_cast<float>(ImpactS);
	Wave->SoundGroup = SOUNDGROUP_Default;
	Wave->bLooping = false;
	Wave->QueueAudio(Pcm.GetData(), Pcm.Num());
	if (UAudioComponent* A = UGameplayStatics::SpawnSound2D(GetWorld(), Wave, Volume))
	{
		ImpactSounds.Add(A);
	}
}

void AAzosIGDirector::ApplyJolt(double Now, FVector& /*Location*/, FRotator& Rotation) const
{
	const double T = Now - CrashAt;
	if (!bCrashed || T < 0.0 || T > JoltS)
	{
		return;
	}
	// the picture is thrown about for a moment and comes to rest
	const double K = FMath::Square(1.0 - T / JoltS) * JoltDeg;
	Rotation.Pitch += K * FMath::Sin(2.0 * PI * JoltHz * T);
	Rotation.Roll += 0.7 * K * FMath::Sin(2.0 * PI * 1.31 * JoltHz * T + 1.0);
	Rotation.Yaw += 0.4 * K * FMath::Sin(2.0 * PI * 0.77 * JoltHz * T + 2.0);
}

// ---- over the picture -----------------------------------------------------------------------------

void AAzosIGDirector::ShowNote(const FString& Text, double Now, double Seconds)
{
	Note = Text;
	NoteUntil = Now + Seconds;
	UE_LOG(LogAzosIG, Display, TEXT("Note on screen: %s"), *Text);
}

void AAzosIGDirector::DrawOverlay(UCanvas* Canvas)
{
	if (Canvas == nullptr)
	{
		return;
	}
	UFont* Font = GEngine != nullptr ? GEngine->GetMediumFont() : nullptr;
	const double Now = FPlatformTime::Seconds();
	const float S = FMath::Max(MinScale, Canvas->ClipY / BaseHeightPx);
	if (bCover)
	{
		// nothing of a half-loaded world is shown: no inside of a wall, no fall through a missing tile
		FCanvasTileItem Back(FVector2D(0.0, 0.0), FVector2D(Canvas->ClipX, Canvas->ClipY), CoverColor);
		Back.BlendMode = SE_BLEND_Opaque;
		Canvas->DrawItem(Back);
		if (Font != nullptr)
		{
			const float X = Canvas->ClipX * 0.5f;
			float Y = Canvas->ClipY * 0.5f - CoverTitlePx * S;
			Y += CentredText(Canvas, Font, TEXT("Loading scenery"), X, Y, CoverTitlePx * S, CoverTitle) + CoverTextPx * S * 0.8f;
			const FString Why = bChecking || (Host.bHaveSim && Host.Sim.bCheckPending)
				? FString::Printf(TEXT("checking the start spot: terrain and buildings %.0f %% loaded"), TilesLoadedPct())
				: FString::Printf(TEXT("terrain and buildings %.0f %% loaded"), TilesLoadedPct());
			Y += CentredText(Canvas, Font, Why, X, Y, CoverTextPx * S, CoverText) + CoverTextPx * S * 0.5f;
			CentredText(Canvas, Font, TEXT("The simulation waits; the picture comes when the place is loaded and clear"), X, Y, CoverTextPx * S, CoverText);
		}
		return;
	}
	if (bCrashed && Now - CrashAt >= 0.0 && Now - CrashAt < FlashS)
	{
		// the moment of the crash: a flash that fades into the crash screen
		const float K = static_cast<float>(1.0 - (Now - CrashAt) / FlashS);
		FCanvasTileItem Flash(FVector2D(0.0, 0.0), FVector2D(Canvas->ClipX, Canvas->ClipY), FLinearColor(1.0f, 0.82f, 0.74f, 0.8f * K * K));
		Flash.BlendMode = SE_BLEND_Translucent;
		Canvas->DrawItem(Flash);
	}
	// while the scenery under the aircraft is missing the picture says so, for as long as it lasts
	const FString Shown = bFallbackGround ? FString(TEXT("SCENERY NOT LOADED here (network): flat ground at the simulator's height")) : Note;
	const bool bNote = Font != nullptr && (bFallbackGround || Now < NoteUntil) && !Shown.IsEmpty();
	const float NoteW = bNote ? TextWidth(Canvas, Font, Shown, NotePx * S) + NotePx * S * 2.0f : 0.0f;
	const float NoteH = NotePx * S * 2.0f;
	const FBox2D NoteRect(FVector2D(Canvas->ClipX * 0.5f - NoteW * 0.5f, Canvas->ClipY * 0.80f), FVector2D(Canvas->ClipX * 0.5f + NoteW * 0.5f, Canvas->ClipY * 0.80f + NoteH));
	// the vision camera's picture, under the pilot guidance and the notes (it keeps clear of them)
	DrawVisionInset(Canvas, Font, S, Now, bNote ? &NoteRect : nullptr);
	// the pilot guidance (advice, state notes, the help card) under the IG's own notes
	DrawGuidePage(Canvas);
	// which simulator this is, and the pause outside the menu: never silent (docs/design/gs-ig-sync.md)
	const bool bHostLive = HostLive(Now);
	const FString Sim = Host.HttpPort > 0 ? FString::Printf(TEXT("simulator on port %d, PID %u"), Host.HttpPort, Host.SimPid)
		: FString::Printf(TEXT("simulator at %s"), *Link.GetHostText());
	const FString Other = Link.GetIgnoredHostText();
	FString Banner;
	if (!Other.IsEmpty())
	{
		Banner = FString::Printf(TEXT("ANOTHER SIMULATOR (%s) IS IGNORED: this IG shows the %s"), *Other, *Sim);
	}
	else if (bHostLive && !Menu.IsOpen() && !bCrashed && Host.SimState == ESimState::Paused)
	{
		Banner = FString::Printf(TEXT("SIMULATION PAUSED (%s)  -  OPTIONS / Esc: menu, or RESUME on the ground station"), *Sim);
	}
	if (!Banner.IsEmpty() && Font != nullptr)
	{
		const float W = TextWidth(Canvas, Font, Banner, NotePx * S) + NotePx * S * 2.0f;
		const float X = Canvas->ClipX * 0.5f;
		const float Y = Canvas->ClipY * BannerY;
		FCanvasTileItem Back(FVector2D(X - W * 0.5f, Y), FVector2D(W, NotePx * S * 2.0f), BannerBack);
		Back.BlendMode = SE_BLEND_Translucent;
		Canvas->DrawItem(Back);
		CentredText(Canvas, Font, Banner, X, Y + NotePx * S * 0.45f, NotePx * S, NoteText);
	}
	if (bNote)
	{
		const float W = NoteW;
		const float H = NoteH;
		const float X = Canvas->ClipX * 0.5f;
		const float Y = Canvas->ClipY * 0.80f;
		FCanvasTileItem Back(FVector2D(X - W * 0.5f, Y), FVector2D(W, H), NoteBack);
		Back.BlendMode = SE_BLEND_Translucent;
		Canvas->DrawItem(Back);
		CentredText(Canvas, Font, Shown, X, Y + NotePx * S * 0.45f, NotePx * S, NoteText);
	}
}
