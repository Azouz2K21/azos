// The ownship. See AzosHelicopter.h, docs/design/heli-model.md and docs/icd/cigi-ig.md
// (articulated parts and components).
#include "AzosHelicopter.h"

#include "AzosAssets.h"
#include "AzosGltf.h"
#include "AzosIG.h"
#include "AzosMeshBuilder.h"
#include "AzosRotorSynth.h"
#include "CesiumGeoreference.h"
#include "CesiumGlobeAnchorComponent.h"
#include "Components/InstancedStaticMeshComponent.h"
#include "Components/PointLightComponent.h"
#include "Components/SpotLightComponent.h"
#include "Engine/Texture2D.h"
#include "ImageCore.h"
#include "ImageUtils.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Misc/CommandLine.h"
#include "Misc/Paths.h"
#include "ProceduralMeshComponent.h"
#include "TextureResource.h"

// windows.h (pulled in by Cesium's nonstd/expected.hpp when exceptions are off, as in the packaged
// game) maps UpdateResource to UpdateResourceW
#ifdef UpdateResource
#undef UpdateResource
#endif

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
	constexpr double BeaconPeriodS = 1.0 / 1.1;    // beacons about 1.1 Hz, strobes a double flash every
	constexpr double StrobePeriodS = 1.3;          // 1.3 s (LIGHTS in groundstation/js/visual_config.js)
	constexpr double StrobeGapS = 0.15;
	constexpr double BeaconOnS = 0.08;
	constexpr double StrobeOnS = 0.05;
	constexpr double SoundFullM = 30.0;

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

	// glTF model (docs/design/heli-model.md)
	const TCHAR* const ModelFileName = TEXT("azos_heli.glb");
	const TCHAR* const ModelOption = TEXT("AzosModel=");
	constexpr double ServoStrokeM = 0.045;         // CIGI servo extension at full command (ICD)
	constexpr double TailServoStrokeM = 0.030;
	constexpr double ModelServoTravelM = 0.064;    // the model's rod travel at full command
	constexpr double ModelTailServoTravelM = 0.02;
	constexpr double SwashFwdM = 0.27;             // the model's forward rod eye ahead of the mast
	constexpr double SwashSpanM = 0.54;            // between its left and right rod eyes
	constexpr double CyclicFullDeg = 12.0;         // CIGI cyclic, collective and pedals at full travel
	constexpr double CollectiveRangeDeg = 20.0;
	constexpr double PedalFullM = 0.08;
	constexpr double ModelStickDeg = 11.0;         // the model's cyclic throw
	constexpr double ModelLeverRestDeg = 6.0;      // and collective lever, bottom and travel
	constexpr double ModelLeverRangeDeg = 17.0;
	const double ModelPedalDeg = FMath::RadiansToDegrees(FMath::Atan(0.06 / 0.17)); // pad 0.06 m on a 0.17 m arm
	// the engine control switches about the panel's normal: OFF, IDLE, FLY (ENG_STRIP.SW_DEG of
	// groundstation/js/visual_config.js)
	constexpr double ModelSwitchDeg[3] = { 60.0, 0.0, -60.0 };
	constexpr double SearchlightTiltDeg = -20.0;
	constexpr int32 MaxTailBlades = 32;
	constexpr float UnlitGlow = 800.0f;            // self-lit materials (displays): about 800 nit
	constexpr float NavGlow = 3000.0f;             // lit bulbs
	constexpr float FlashGlow = 30000.0f;
	constexpr float LandingGlow = 30000.0f;
	// the panel's MASTER WARNING lamp flashes (LAMP_BLINK_MS of groundstation/js/visual_config.js)
	constexpr double MasterFlashPeriodS = 0.70;
	constexpr double MasterFlashOnS = 0.42;
	constexpr int32 MaxTextureSize = 8192;

	FVector Cm(double X, double Y, double Z) { return FVector(X, Y, Z) * CmPerM; }

	// The glTF file's frame (x right, y up, z aft; right-handed) to the actor's (x forward, y right,
	// z up). The mirror between them reverses rotations: same axis (mapped), opposite angle.
	FVector FileToUe(const FVector& V) { return FVector(-V.Z, V.X, V.Y); }
	FVector FileToUe(const FVector3f& V) { return FVector(-V.Z, V.X, V.Y); }
	FQuat FileToUe(const FQuat& Q) { return FQuat(Q.Z, -Q.X, -Q.Y, Q.W); }
	FVector FileScaleToUe(const FVector& S) { return FVector(S.Z, S.X, S.Y); }
	const FVector FileX(1.0, 0.0, 0.0);
	const FVector FileY(0.0, 1.0, 0.0);
	const FVector FileZ(0.0, 0.0, 1.0);
	/** A rotation of Deg about a file axis (right-hand rule in the file), in the actor's frame. */
	FQuat FileRotation(const FVector& FileAxis, double Deg) { return FileToUe(FQuat(FileAxis, FMath::DegreesToRadians(Deg))); }

	/** -AzosModel=<path>, else the packaged copy (<project>/Models), else the source tree's. */
	FString ModelPath()
	{
		FString Option;
		if (FParse::Value(FCommandLine::Get(), ModelOption, Option))
		{
			return Option.TrimQuotes();
		}
		const FString Packaged = FPaths::Combine(FPaths::ProjectDir(), TEXT("Models"), ModelFileName);
		const FString Source = FPaths::Combine(FPaths::ProjectDir(), TEXT("../../../assets/models"), ModelFileName);
		return FPaths::ConvertRelativePathToFull(FPaths::FileExists(Packaged) ? Packaged : Source);
	}

	/** An sRGB texture with a full mip chain (2x2 box filter) from a PNG or JPEG. */
	UTexture2D* MakeTexture(const TArray<uint8>& Encoded)
	{
		FImage Image;
		if (Encoded.Num() == 0 || !FImageUtils::DecompressImage(Encoded.GetData(), Encoded.Num(), Image))
		{
			return nullptr;
		}
		Image.ChangeFormat(ERawImageFormat::BGRA8, EGammaSpace::sRGB);
		int32 W = Image.SizeX;
		int32 H = Image.SizeY;
		if (W <= 0 || H <= 0 || W > MaxTextureSize || H > MaxTextureSize)
		{
			return nullptr;
		}
		UTexture2D* T = UTexture2D::CreateTransient(W, H, PF_B8G8R8A8);
		if (T == nullptr)
		{
			return nullptr;
		}
		FTexturePlatformData* Data = T->GetPlatformData();
		TArray64<uint8> Level = MoveTemp(Image.RawData);
		for (int32 Mip = 0;; ++Mip)
		{
			FTexture2DMipMap* M = &Data->Mips[0];
			if (Mip > 0)
			{
				M = new FTexture2DMipMap(W, H, 1);
				Data->Mips.Add(M);
			}
			M->BulkData.Lock(LOCK_READ_WRITE);
			FMemory::Memcpy(M->BulkData.Realloc(Level.Num()), Level.GetData(), Level.Num());
			M->BulkData.Unlock();
			if (W == 1 && H == 1)
			{
				break;
			}
			const int32 W2 = FMath::Max(W / 2, 1);
			const int32 H2 = FMath::Max(H / 2, 1);
			TArray64<uint8> Next;
			Next.SetNumUninitialized(static_cast<int64>(W2) * H2 * 4);
			for (int32 Y = 0; Y < H2; ++Y)
			{
				const int64 Y0 = FMath::Min(2 * Y, H - 1);
				const int64 Y1 = FMath::Min(2 * Y + 1, H - 1);
				for (int32 X = 0; X < W2; ++X)
				{
					const int64 X0 = FMath::Min(2 * X, W - 1);
					const int64 X1 = FMath::Min(2 * X + 1, W - 1);
					for (int32 C = 0; C < 4; ++C)
					{
						const int32 Sum = Level[(Y0 * W + X0) * 4 + C] + Level[(Y0 * W + X1) * 4 + C] + Level[(Y1 * W + X0) * 4 + C] + Level[(Y1 * W + X1) * 4 + C];
						Next[(static_cast<int64>(Y) * W2 + X) * 4 + C] = static_cast<uint8>((Sum + 2) / 4);
					}
				}
			}
			Level = MoveTemp(Next);
			W = W2;
			H = H2;
		}
		T->SRGB = true;
		T->NeverStream = true;
		T->AddressX = TA_Clamp;
		T->AddressY = TA_Clamp;
		T->UpdateResource();
		return T;
	}

	/** Instance of the generated model material for a glTF material (stand-ins without textures). */
	UMaterialInstanceDynamic* ModelMaterial(UObject* Outer, const FAzosGltfMaterial& M, const TArray<UTexture2D*>& Textures)
	{
		using EAlpha = FAzosGltfMaterial::EAlpha;
		const TCHAR* Name = M.Alpha == EAlpha::Blend ? TEXT("M_AzosModelGlass")
						  : M.Alpha == EAlpha::Mask  ? TEXT("M_AzosModelMasked")
						  : M.bDoubleSided           ? TEXT("M_AzosModelTwoSided")
													 : TEXT("M_AzosModel");
		UMaterialInterface* Base = AzosAssets::Generated(Name);
		if (Base == nullptr)
		{
			return M.Alpha == EAlpha::Blend ? AzosAssets::Glass(Outer) : AzosAssets::Paint(Outer, M.BaseColor, M.Roughness, M.Metallic);
		}
		UMaterialInstanceDynamic* D = UMaterialInstanceDynamic::Create(Base, Outer);
		D->SetVectorParameterValue(TEXT("Color"), M.BaseColor);
		if (Textures.IsValidIndex(M.BaseColorImage) && Textures[M.BaseColorImage] != nullptr)
		{
			D->SetTextureParameterValue(TEXT("BaseTexture"), Textures[M.BaseColorImage]);
		}
		D->SetScalarParameterValue(TEXT("Roughness"), M.Roughness);
		D->SetScalarParameterValue(TEXT("Metallic"), M.Metallic);
		D->SetScalarParameterValue(TEXT("Glow"), M.bUnlit ? UnlitGlow : 0.0f);
		return D;
	}

	bool IsBulb(const FString& Name)
	{
		return Name.EndsWith(TEXT("_bulb")) || Name == TEXT("light_landing_lens");
	}

	/** The panel's master lamps: node, lit colour (K.mwOn, K.mcOn of groundstation/js/visual_config.js). */
	bool PanelLamp(const FString& Name, bool& bWarning, FLinearColor& On)
	{
		bWarning = Name == TEXT("ck_lamp_master_warning");
		if (!bWarning && Name != TEXT("ck_lamp_master_caution"))
		{
			return false;
		}
		On = FLinearColor::FromSRGBColor(bWarning ? FColor(0xff, 0x2a, 0x1a) : FColor(0xff, 0xb0, 0x20));
		return true;
	}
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
	if (!BuildGltfModel())
	{
		BuildPlaceholder();
	}
	BuildCommon();
}

USceneComponent* AAzosHelicopter::GltfNode(const TCHAR* Name) const
{
	USceneComponent* const* C = GltfByName.Find(Name);
	return C != nullptr ? *C : nullptr;
}

TArray<TPair<FString, UMeshComponent*>> AAzosHelicopter::GetScreens() const
{
	// docs/design/heli-model.md, Cockpit > Screens: the node and the display page it shows
	const TPair<const TCHAR*, const TCHAR*> Nodes[] = {
		{ TEXT("SCREEN_PFD"), TEXT("pfd") },
		{ TEXT("SCREEN_STBY"), TEXT("pfd") },
		{ TEXT("SCREEN_ND"), TEXT("nd") },
		{ TEXT("SCREEN_ENG"), TEXT("eng") },
		{ TEXT("SCREEN_CAS"), TEXT("cas") },
	};
	TArray<TPair<FString, UMeshComponent*>> Out;
	for (const TPair<const TCHAR*, const TCHAR*>& N : Nodes)
	{
		if (UMeshComponent* M = Cast<UMeshComponent>(GltfNode(N.Key)))
		{
			Out.Emplace(N.Value, M);
		}
	}
	return Out;
}

bool AAzosHelicopter::BuildGltfModel()
{
	const FString Path = ModelPath();
	if (Path.Equals(TEXT("none"), ESearchCase::IgnoreCase))
	{
		UE_LOG(LogAzosIG, Display, TEXT("Helicopter: the placeholder model (-AzosModel=none)"));
		return false;
	}
	const double Start = FPlatformTime::Seconds();
	FAzosGltf G;
	FString Error;
	if (!G.Load(Path, Error))
	{
		UE_LOG(LogAzosIG, Warning, TEXT("Helicopter model %s: %s: using the placeholder (export it with tools/export_heli_glb.py)"), *Path, *Error);
		return false;
	}
	const TCHAR* const Required[] = { TEXT("heli"), TEXT("mr_head"), TEXT("mr_hub"), TEXT("mr_swash_stationary"), TEXT("mr_swash_rotating"),
		TEXT("tr_hub"), TEXT("skid_left"), TEXT("skid_right") };
	TArray<FString> Missing;
	for (const TCHAR* R : Required)
	{
		if (G.FindNode(R) == INDEX_NONE)
		{
			Missing.Add(R);
		}
	}
	if (Missing.Num() > 0)
	{
		UE_LOG(LogAzosIG, Warning, TEXT("Helicopter model %s lacks the node(s) %s (docs/design/heli-model.md): using the placeholder"), *Path,
			*FString::Join(Missing, TEXT(", ")));
		return false;
	}
	BuildGltfMaterials(G);
	GltfPanelLamps.Reset();
	BuildGltfNodes(G, G.FindNode(TEXT("heli")));
	bGltf = true;

	// Articulated nodes
	GltfHub = GltfNode(TEXT("mr_hub"));
	GltfSwashStationary = GltfNode(TEXT("mr_swash_stationary"));
	GltfSwashRotating = GltfNode(TEXT("mr_swash_rotating"));
	for (int32 I = 0; I < MainBlades; ++I)
	{
		auto Blade = [this, I](const TCHAR* Part) { return GltfNode(*FString::Printf(TEXT("mr_blade%d%s"), I, Part)); };
		FGltfBlade B;
		B.Flap = Blade(TEXT("_flap"));
		B.Flexbeam = Blade(TEXT("_flexbeam"));
		B.Lag = Blade(TEXT("_lag"));
		B.Pitch = Blade(TEXT("_pitch"));
		B.Blade = Blade(TEXT(""));
		B.HornTip = Blade(TEXT("_horn_tip"));
		B.PitchLink = GltfNode(*FString::Printf(TEXT("mr_pitchlink%d"), I));
		GltfBlades.Add(B);
	}
	GltfServoRods = { GltfNode(TEXT("mr_servo_fwd_rod")), GltfNode(TEXT("mr_servo_left_rod")), GltfNode(TEXT("mr_servo_right_rod")),
		GltfNode(TEXT("tr_servo_rod")) };
	GltfTailHub = GltfNode(TEXT("tr_hub"));
	for (int32 K = 0; K < MaxTailBlades; ++K)
	{
		if (USceneComponent* C = GltfNode(*FString::Printf(TEXT("tr_blade%d"), K)))
		{
			GltfTailBlades.Add(C);
		}
	}
	GltfSkids = { GltfNode(TEXT("skid_left")), GltfNode(TEXT("skid_right")) };
	for (const TCHAR* Name : { TEXT("skid_crosstube_front_left"), TEXT("skid_crosstube_rear_left"), TEXT("skid_crosstube_front_right"),
			 TEXT("skid_crosstube_rear_right") })
	{
		if (USceneComponent* C = GltfNode(Name))
		{
			// from the belly attachment down to the skid tube
			GltfCrosstubes.Add(C);
			GltfCrosstubeM.Add(FMath::Max(0.1, GltfRest.FindChecked(C).GetTranslation().Z / CmPerM - SkidHeightM));
		}
	}
	GltfCyclics = { GltfNode(TEXT("ck_cyclic_left")), GltfNode(TEXT("ck_cyclic_right")) };
	GltfCollectives = { GltfNode(TEXT("ck_collective_left")), GltfNode(TEXT("ck_collective_right")) };
	GltfPedals = { GltfNode(TEXT("ck_pedal_left_l")), GltfNode(TEXT("ck_pedal_left_r")), GltfNode(TEXT("ck_pedal_right_l")),
		GltfNode(TEXT("ck_pedal_right_r")) };
	GltfPilot = GltfNode(TEXT("pilot"));
	GltfEngSwitches.Reset();
	for (const TCHAR* Name : { TEXT("ck_eng_switch_1"), TEXT("ck_eng_switch_2") })
	{
		if (USceneComponent* C = GltfNode(Name))
		{
			GltfEngSwitches.Add(C);
		}
	}
	for (int32 K = 0; K < 2; ++K)
	{
		if (const USceneComponent* E = GltfNode(K == 0 ? TEXT("engine_left_exhaust") : TEXT("engine_right_exhaust")))
		{
			HazeLocal[K] = E->GetComponentTransform().GetRelativeTransform(GetActorTransform()).GetTranslation();
		}
	}
	BuildGltfLamps();
	UE_LOG(LogAzosIG, Display, TEXT("Helicopter model %s: %d nodes, %d triangles, %d materials, %d textures (%.0f ms)"), *Path, G.Nodes.Num(),
		G.TriangleCount, G.Materials.Num(), G.Images.Num(), (FPlatformTime::Seconds() - Start) * 1000.0);
	return true;
}

void AAzosHelicopter::BuildGltfMaterials(const FAzosGltf& G)
{
	for (const TArray<uint8>& Image : G.Images)
	{
		GltfTextures.Add(MakeTexture(Image));
	}
	for (const FAzosGltfMaterial& M : G.Materials)
	{
		GltfMaterials.Add(ModelMaterial(this, M, GltfTextures));
	}
}

void AAzosHelicopter::BuildGltfNodes(const FAzosGltf& G, int32 RootNode)
{
	UMaterialInterface* Fallback = AzosAssets::Paint(this, FLinearColor(0.5f, 0.5f, 0.5f));
	USceneComponent* Model = Node(TEXT("Model"), Ownship, FVector::ZeroVector);
	TArray<TPair<int32, USceneComponent*>> Stack;
	for (int32 K : G.Nodes[RootNode].Children)
	{
		Stack.Emplace(K, Model);
	}
	while (Stack.Num() > 0)
	{
		const TPair<int32, USceneComponent*> Item = Stack.Pop();
		const FAzosGltfNode& N = G.Nodes[Item.Key];
		const FString Label = TEXT("gltf_") + (N.Name.IsEmpty() ? FString::Printf(TEXT("node%d"), Item.Key) : N.Name);
		USceneComponent* C = nullptr;
		if (N.Mesh != INDEX_NONE)
		{
			UProceduralMeshComponent* M = NewObject<UProceduralMeshComponent>(this, MakeUniqueObjectName(this, UProceduralMeshComponent::StaticClass(), FName(*Label)));
			M->SetCollisionEnabled(ECollisionEnabled::NoCollision);
			M->bUseAsyncCooking = true;
			const bool bBulb = IsBulb(N.Name);
			bool bWarningLamp = false;
			FLinearColor LampOn;
			const bool bPanelLamp = PanelLamp(N.Name, bWarningLamp, LampOn);
			int32 Section = 0;
			for (const FAzosGltfPrimitive& P : G.Meshes[N.Mesh])
			{
				const int32 Count = P.Positions.Num();
				TArray<FVector> Positions;
				TArray<FVector> Normals;
				TArray<FVector2D> UVs;
				TArray<FColor> Colors;
				TArray<int32> Triangles;
				Positions.SetNumUninitialized(Count);
				Normals.SetNumUninitialized(Count);
				UVs.SetNumUninitialized(Count);
				Colors.SetNumUninitialized(Count);
				for (int32 V = 0; V < Count; ++V)
				{
					Positions[V] = FileToUe(P.Positions[V]) * CmPerM;
					Normals[V] = P.Normals.IsValidIndex(V) ? FileToUe(P.Normals[V]) : FVector::UpVector;
					UVs[V] = P.UVs.IsValidIndex(V) ? FVector2D(P.UVs[V]) : FVector2D::ZeroVector;
					Colors[V] = P.Colors.IsValidIndex(V) ? P.Colors[V].ToFColor(false) : FColor::White; // linear, as in the file
				}
				// glTF front faces wind counter-clockwise; the mirror between the frames (FileToUe) makes
				// that clockwise seen from the front, Unreal's front face, so the indices stay as they
				// are (swapping them turned every one-sided surface inside out: the screens vanished)
				Triangles = P.Indices;
				M->CreateMeshSection(Section, Positions, Triangles, Normals, UVs, Colors, TArray<FProcMeshTangent>(), false);
				UMaterialInterface* Material = GltfMaterials.IsValidIndex(P.Material) && GltfMaterials[P.Material] != nullptr
												   ? GltfMaterials[P.Material]
												   : Fallback;
				if (bBulb && G.Materials.IsValidIndex(P.Material))
				{
					// each lamp switches its own bulb: a material of its own, dark until lit
					if (UMaterialInstanceDynamic* Own = ModelMaterial(this, G.Materials[P.Material], GltfTextures))
					{
						Own->SetScalarParameterValue(TEXT("Glow"), 0.0f);
						GltfMaterials.Add(Own);
						GltfBulbs.Add(N.Name, Own);
						Material = Own;
					}
				}
				else if (bPanelLamp && G.Materials.IsValidIndex(P.Material))
				{
					// a master lamp: a material of its own, its colour set as the simulator lights it
					if (UMaterialInstanceDynamic* Own = ModelMaterial(this, G.Materials[P.Material], GltfTextures))
					{
						GltfMaterials.Add(Own);
						FPanelLamp L;
						L.Material = Own;
						L.Off = G.Materials[P.Material].BaseColor;
						L.On = LampOn;
						L.bWarning = bWarningLamp;
						GltfPanelLamps.Add(L);
						Material = Own;
					}
				}
				M->SetMaterial(Section, Material);
				++Section;
			}
			if (bBulb)
			{
				M->SetCastShadow(false);
			}
			C = M;
		}
		else
		{
			C = NewObject<USceneComponent>(this, MakeUniqueObjectName(this, USceneComponent::StaticClass(), FName(*Label)));
		}
		C->SetupAttachment(Item.Value);
		const FTransform Rest(FileToUe(N.Rotation), FileToUe(N.Translation) * CmPerM, FileScaleToUe(N.Scale));
		C->SetRelativeTransform(Rest);
		C->RegisterComponent();
		AddInstanceComponent(C);
		GltfRest.Add(C, Rest);
		if (!N.Name.IsEmpty() && !GltfByName.Contains(N.Name))
		{
			GltfByName.Add(N.Name, C);
		}
		for (int32 K : N.Children)
		{
			Stack.Emplace(K, C);
		}
	}
}

void AAzosHelicopter::BuildGltfLamps()
{
	struct FDef
	{
		const TCHAR* Node;
		ELamp Kind;
		FLinearColor Color;
	};
	const FDef Defs[] = {
		{ TEXT("light_nav_left"), ELamp::Nav, Red },
		{ TEXT("light_nav_right"), ELamp::Nav, Green },
		{ TEXT("light_nav_tail"), ELamp::Nav, White },
		{ TEXT("light_beacon_top"), ELamp::Beacon, Red },
		{ TEXT("light_beacon_bottom"), ELamp::Beacon, Red },
		{ TEXT("light_strobe_left"), ELamp::Strobe, White },
		{ TEXT("light_strobe_right"), ELamp::Strobe, White },
	};
	for (const FDef& D : Defs)
	{
		USceneComponent* At = GltfNode(D.Node);
		if (At == nullptr)
		{
			continue;
		}
		const bool bNav = D.Kind == ELamp::Nav;
		UPointLightComponent* P = NewObject<UPointLightComponent>(this, MakeUniqueObjectName(this, UPointLightComponent::StaticClass(), FName(D.Node)));
		P->SetupAttachment(At);
		P->SetIntensityUnits(ELightUnits::Candelas);
		P->SetIntensity(bNav ? NavCd : StrobeCd);
		P->SetLightColor(D.Color);
		P->SetAttenuationRadius((bNav ? NavReachM : StrobeReachM) * CmPerM);
		P->SetCastShadows(false);
		P->RegisterComponent();
		P->SetVisibility(false);
		FLamp L;
		L.Light = P;
		L.Kind = D.Kind;
		L.Bulb = GltfBulbs.FindRef(FString(D.Node) + TEXT("_bulb"));
		Lamps.Add(L);
	}
	LandingLens = GltfBulbs.FindRef(TEXT("light_landing_lens"));
}

void AAzosHelicopter::BuildPlaceholder()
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

	// Navigation lights, beacon and strobes, with glowing bulbs (one bulb section per lamp)
	struct FDef
	{
		const TCHAR* Name;
		FVector At;
		FLinearColor Color;
		ELamp Kind;
	};
	const FDef Defs[] = {
		{ TEXT("Nav_Left"), FVector(-4.8, -1.12, 0.62), Red, ELamp::Nav },
		{ TEXT("Nav_Right"), FVector(-4.8, 1.12, 0.62), Green, ELamp::Nav },
		{ TEXT("Nav_Tail"), FVector(-6.95, 0, 1.0), White, ELamp::Nav },
		{ TEXT("Strobe_Top"), FVector(-0.7, 0, 1.3), Red, ELamp::Beacon },
		{ TEXT("Strobe_Left"), FVector(-4.8, -1.12, 0.72), White, ELamp::Strobe },
		{ TEXT("Strobe_Right"), FVector(-4.8, 1.12, 0.72), White, ELamp::Strobe },
	};
	Bulbs = MeshNode(TEXT("Bulbs"), Ownship);
	Bulbs->SetCastShadow(false);
	int32 Section = 0;
	for (const FDef& D : Defs)
	{
		const bool bNav = D.Kind == ELamp::Nav;
		UPointLightComponent* P = NewObject<UPointLightComponent>(this, D.Name);
		P->SetupAttachment(Ownship);
		P->SetRelativeLocation(D.At * CmPerM);
		P->SetIntensityUnits(ELightUnits::Candelas);
		P->SetIntensity(bNav ? NavCd : StrobeCd);
		P->SetLightColor(D.Color);
		P->SetAttenuationRadius((bNav ? NavReachM : StrobeReachM) * CmPerM);
		P->SetCastShadows(false);
		P->RegisterComponent();
		P->SetVisibility(false);
		FAzosMeshBuilder B;
		B.Ellipsoid(D.At, FVector(0.045), 6, 10);
		B.Commit(Bulbs, Section, AzosAssets::Emissive(this, D.Color, bNav ? 40.0f : 400.0f));
		Bulbs->SetMeshSectionVisible(Section, false);
		FLamp L;
		L.Light = P;
		L.Kind = D.Kind;
		L.Section = Section;
		Lamps.Add(L);
		++Section;
	}
}

void AAzosHelicopter::BuildCommon()
{
	// Rotor blur disc at the hub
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

	// Searchlight (not in the glTF model): under the nose, right of the centre line
	UMaterialInstanceDynamic* Dark = AzosAssets::Paint(this, FLinearColor(0.04f, 0.04f, 0.045f), 0.6f);
	PaintMaterials.Add(Dark);
	Searchlight = Node(TEXT("Searchlight"), Ownship, bGltf ? FVector(2.1, 0.45, -1.02) : FVector(2.0, 0.45, -0.85), FRotator(SearchlightTiltDeg, 0.0, 0.0));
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

	// Landing light: the glTF lamp's beam is along its node's +z (file frame), the actor's -x there
	LandingLight = NewObject<USpotLightComponent>(this, TEXT("LandingLight"));
	if (USceneComponent* Lamp = bGltf ? GltfNode(TEXT("light_landing")) : nullptr)
	{
		LandingLight->SetupAttachment(Lamp);
		LandingLight->SetRelativeRotation(FRotator(0.0, 180.0, 0.0));
	}
	else
	{
		LandingLight->SetupAttachment(Ownship);
		LandingLight->SetRelativeLocationAndRotation(Cm(2.6, 0, -0.7), FRotator(-12.0, 0.0, 0.0));
	}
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
	if (bGltf)
	{
		// the glTF cabin has its own lining and panel: only the pilot figure is in the way
		if (GltfPilot != nullptr)
		{
			GltfPilot->SetVisibility(!bInCockpit, true);
		}
		return;
	}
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
	for (TArray<UMaterialInstanceDynamic*>* List : { &PaintMaterials, &GltfMaterials })
	{
		for (UMaterialInstanceDynamic* M : *List)
		{
			if (M != nullptr)
			{
				M->SetScalarParameterValue(TEXT("Wetness"), Wetness);
			}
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
		const float Gain = Volume * static_cast<float>(SoundFullM / FMath::Max(DistM, SoundFullM));
		const bool bEngine = S.bEngineRunning[0] || S.bEngineRunning[1];
		const float N1 = FMath::Max(S.EngineN1[0], S.EngineN1[1]);
		const bool bPaused = S.SimState != ESimState::Running;
		// the blade slap grows with the power drawn, as a fraction of the engine rating the simulator
		// gives (rotor component, Data 6: HELI_P_MCP); none given, no slap modulation
		const float PowerFraction = S.RotorRatedW > 0.0f ? S.RotorPowerW / S.RotorRatedW : 0.0f;
		Sound->SetState(bPaused ? 0.0f : S.RotorNrPct, PowerFraction, bPaused ? 0.0f : N1, bEngine && !bPaused, Gain);
	}
}

void AAzosHelicopter::ApplyParts(const FAzosHostState& S, double Now)
{
	const bool bBlur = bHaveDiscMaterial && NrPct > BlurOnPct;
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
	if (S.bHavePart[PartSearchlight])
	{
		const AzosCigi::FArtPart& A = S.Part[PartSearchlight];
		Searchlight->SetRelativeRotation(FRotator(SearchlightTiltDeg + A.Pitch, A.Yaw, 0.0));
	}
	if (bGltf)
	{
		ApplyGltfParts(S, Now);
		return;
	}
	const double Dt = FMath::Clamp(Now - S.PartTime, 0.0, MaxExtrapolationS);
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
}

void AAzosHelicopter::SetJoint(USceneComponent* C, const FQuat& Joint, const FVector& OffsetCm) const
{
	const FTransform* Rest = C != nullptr ? GltfRest.Find(C) : nullptr;
	if (Rest != nullptr)
	{
		C->SetRelativeLocationAndRotation(Rest->GetTranslation() + OffsetCm, Rest->GetRotation() * Joint);
	}
}

void AAzosHelicopter::ApplyGltfParts(const FAzosHostState& S, double Now)
{
	// Joints as docs/design/heli-model.md: angles about the node's own axes in the file frame
	const double Dt = FMath::Clamp(Now - S.PartTime, 0.0, MaxExtrapolationS);
	const bool bBlur = bHaveDiscMaterial && NrPct > BlurOnPct;
	auto Part = [&S](int32 Id) -> const AzosCigi::FArtPart* { return S.bHavePart[Id] ? &S.Part[Id] : nullptr; };

	// Rotor head: Psi = azimuth of blade 1 (file blade 0) from over the tail, towards the right
	double PsiDeg = 0.0;
	if (const AzosCigi::FArtPart* A = Part(PartMrHub))
	{
		PsiDeg = FMath::Fmod(A->Yaw + S.MainRotorRateDegS * Dt, 360.0);
	}
	SetJoint(GltfHub, FileRotation(FileY, PsiDeg));
	for (int32 K = 0; K < GltfBlades.Num(); ++K)
	{
		const FGltfBlade& B = GltfBlades[K];
		if (B.Blade != nullptr)
		{
			B.Blade->SetVisibility(!bBlur, true);
		}
		if (const AzosCigi::FArtPart* A = Part(PartMrBlade1 + K))
		{
			// CIGI: Pitch = flap (up), Yaw = lead-lag (lag negative), Roll = feathering (nose up)
			SetJoint(B.Flap, FileRotation(FileX, -A->Pitch));
			SetJoint(B.Flexbeam, FileRotation(FileX, -0.5 * A->Pitch));
			SetJoint(B.Lag, FileRotation(FileY, A->Yaw));
			SetJoint(B.Pitch, FileRotation(FileZ, A->Roll));
		}
	}

	// Servo rods (the ICD's stroke scaled to the model's travel), swashplate on their eyes
	double Travel[Servos] = {};
	for (int32 K = 0; K < Servos; ++K)
	{
		if (const AzosCigi::FArtPart* A = Part(PartServoFwd + K))
		{
			const bool bTail = K == Servos - 1;
			Travel[K] = (bTail ? ModelTailServoTravelM : ModelServoTravelM) * FMath::Clamp(A->X / (bTail ? TailServoStrokeM : ServoStrokeM), -1.0, 1.0);
		}
	}
	for (int32 K = 0; K < Servos && K < GltfServoRods.Num(); ++K)
	{
		// main rods slide along the mast (file y), the tail rod across the fan (file x)
		SetJoint(GltfServoRods[K], FQuat::Identity, FileToUe((K == Servos - 1 ? FileX : FileY) * Travel[K]) * CmPerM);
	}
	const double Rise = 0.5 * (Travel[1] + Travel[2]);
	const double SlopeFwd = (Travel[0] - Rise) / SwashFwdM;
	const double SlopeRight = (Travel[2] - Travel[1]) / SwashSpanM;
	const FVector Normal = FVector(-SlopeRight, 1.0, SlopeFwd).GetSafeNormal();
	SetJoint(GltfSwashStationary, FileToUe(FQuat::FindBetweenNormals(FileY, Normal)), FileToUe(FileY * Rise) * CmPerM);
	SetJoint(GltfSwashRotating, FileRotation(FileY, PsiDeg));

	// Pitch links: from the lower ball on the rotating ring to the blade's horn (after the blades moved)
	for (const FGltfBlade& B : GltfBlades)
	{
		const FTransform* Rest = B.PitchLink != nullptr ? GltfRest.Find(B.PitchLink) : nullptr;
		if (Rest == nullptr || B.HornTip == nullptr || B.PitchLink->GetAttachParent() == nullptr)
		{
			continue;
		}
		const FVector Tip = B.PitchLink->GetAttachParent()->GetComponentTransform().InverseTransformPosition(B.HornTip->GetComponentLocation());
		const FVector Rod = Tip - Rest->GetTranslation();
		const double Length = Rod.Size();
		if (Length > KINDA_SMALL_NUMBER)
		{
			// the rod's mesh is 1 m along the node's +y (the actor's +z): scale it to the length
			const FVector Scale = Rest->GetScale3D();
			B.PitchLink->SetRelativeTransform(FTransform(FQuat::FindBetweenNormals(FVector::UpVector, Rod / Length), Rest->GetTranslation(),
				FVector(Scale.X, Scale.Y, Length / CmPerM)));
		}
	}

	// Fenestron: the hub turns about the fan axis (file x), the blades feather about their span
	if (const AzosCigi::FArtPart* A = Part(PartTrHub))
	{
		SetJoint(GltfTailHub, FileRotation(FileX, -FMath::Fmod(A->Yaw + S.TailRotorRateDegS * Dt, 360.0)));
	}
	if (const AzosCigi::FArtPart* A = Part(PartTrBlades))
	{
		for (USceneComponent* C : GltfTailBlades)
		{
			SetJoint(C, FileRotation(FileY, A->Roll));
		}
	}

	// The engine control switches where the simulator has them (an older one does not say: they stay)
	for (int32 K = 0; K < GltfEngSwitches.Num() && K < 2; ++K)
	{
		if (S.EngineSwitch[K] >= AzosScene::SwitchOff && S.EngineSwitch[K] <= AzosScene::SwitchFly)
		{
			SetJoint(GltfEngSwitches[K], FileRotation(FileZ, ModelSwitchDeg[S.EngineSwitch[K]]));
		}
	}

	// Cockpit controls, both seats
	if (const AzosCigi::FArtPart* A = Part(PartCyclic))
	{
		const double Lon = FMath::Clamp(A->Pitch / CyclicFullDeg, -1.0, 1.0);
		const double Lat = FMath::Clamp(A->Roll / CyclicFullDeg, -1.0, 1.0);
		const FQuat Q = FileToUe(FQuat(FileX, FMath::DegreesToRadians(-ModelStickDeg * Lon)) * FQuat(FileZ, FMath::DegreesToRadians(-ModelStickDeg * Lat)));
		for (USceneComponent* C : GltfCyclics)
		{
			SetJoint(C, Q);
		}
	}
	if (const AzosCigi::FArtPart* A = Part(PartCollective))
	{
		const FQuat Q = FileRotation(FileX, ModelLeverRestDeg + ModelLeverRangeDeg * FMath::Clamp(A->Pitch / CollectiveRangeDeg, 0.0, 1.0));
		for (USceneComponent* C : GltfCollectives)
		{
			SetJoint(C, Q);
		}
	}
	if (const AzosCigi::FArtPart* A = Part(PartPedals))
	{
		const double Ped = FMath::Clamp(A->X / PedalFullM, -1.0, 1.0);
		for (int32 K = 0; K < GltfPedals.Num(); ++K)
		{
			const double Side = (K % 2 == 0) ? -1.0 : 1.0; // left pedal, right pedal of each seat
			SetJoint(GltfPedals[K], FileRotation(FileX, -Side * Ped * ModelPedalDeg));
		}
	}

	// Skids rise by the compression; the cross tubes shorten with them
	if (const AzosCigi::FArtPart* A = Part(PartSkids))
	{
		const double UpM = FMath::Max(0.0, -A->Z);
		for (USceneComponent* C : GltfSkids)
		{
			SetJoint(C, FQuat::Identity, FileToUe(FileY * UpM) * CmPerM);
		}
		for (int32 K = 0; K < GltfCrosstubes.Num(); ++K)
		{
			const FVector Scale = GltfRest.FindChecked(GltfCrosstubes[K]).GetScale3D();
			const double Ratio = FMath::Max(0.1, (GltfCrosstubeM[K] - UpM) / GltfCrosstubeM[K]);
			GltfCrosstubes[K]->SetRelativeScale3D(FVector(Scale.X, Scale.Y, Scale.Z * Ratio));
		}
	}
}

void AAzosHelicopter::ApplyLights(const FAzosHostState& S, double Now)
{
	const bool bNav = S.bLight[CompNavLights];
	const bool bStrobes = S.bLight[CompStrobes];
	const bool bBeacon = bStrobes && FMath::Fmod(Now, BeaconPeriodS) < BeaconOnS;
	const double T = FMath::Fmod(Now, StrobePeriodS);
	const bool bWhite = bStrobes && (T < StrobeOnS || (T >= StrobeGapS && T < StrobeGapS + StrobeOnS));
	for (const FLamp& L : Lamps)
	{
		const bool bOn = L.Kind == ELamp::Nav ? bNav : (L.Kind == ELamp::Beacon ? bBeacon : bWhite);
		L.Light->SetVisibility(bOn);
		if (L.Section != INDEX_NONE && Bulbs != nullptr)
		{
			Bulbs->SetMeshSectionVisible(L.Section, bOn);
		}
		if (L.Bulb != nullptr)
		{
			L.Bulb->SetScalarParameterValue(TEXT("Glow"), bOn ? (L.Kind == ELamp::Nav ? NavGlow : FlashGlow) : 0.0f);
		}
	}
	const bool bLanding = S.bLight[CompLandingLight];
	LandingLight->SetVisibility(bLanding);
	if (LandingLens != nullptr)
	{
		LandingLens->SetScalarParameterValue(TEXT("Glow"), bLanding ? LandingGlow : 0.0f);
	}
	SearchlightBeam->SetVisibility(S.bLight[CompSearchlight]);
	// the panel's master lamps as the simulator's annunciators have them (Pilot aids; an older
	// simulator: dark), the warning flashing
	const bool bFlash = FMath::Fmod(Now, MasterFlashPeriodS) < MasterFlashOnS;
	for (const FPanelLamp& L : GltfPanelLamps)
	{
		const bool bLit = L.bWarning ? (S.Aids.bMasterWarning && bFlash) : S.Aids.bMasterCaution;
		L.Material->SetVectorParameterValue(TEXT("Color"), bLit ? L.On : L.Off);
	}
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
		const FVector At = T.TransformPosition(HazeLocal[K]);
		const FRotator Face = FRotationMatrix::MakeFromZ(Viewer - At).Rotator();
		Haze->UpdateInstanceTransform(K, FTransform(Face, At, FVector(bOn ? 1.2 : 0.0)), true, false, true);
		Haze->SetCustomDataValue(K, 0, FMath::Clamp(S.EngineN1[K] / 100.0f, 0.0f, 1.0f), false);
	}
	Haze->MarkRenderStateDirty();
}
