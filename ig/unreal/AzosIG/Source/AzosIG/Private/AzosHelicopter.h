// The ownship, placed on the globe by a Cesium globe anchor and animated from the host's Entity,
// Rate, Articulated Part and Component Control packets (docs/icd/cigi-ig.md). Also owns the
// aircraft's lights, rotor blur disc, downwash dust, exhaust heat haze and procedural sound.
//
// The model is the ground station's H135-class helicopter, read at run time from the binary glTF
// that tools/export_heli_glb.py writes (assets/models/azos_heli.glb; -AzosModel=<path> picks
// another file, -AzosModel=none the placeholder). Its named nodes keep their pivots and are driven
// as docs/design/heli-model.md describes: rotor head, swashplate, pitch links, blades (flap,
// lead-lag, feathering), servo rods, fenestron, skids, cockpit controls and lamps. The file's frame
// (metres, y up, x right, z aft, right-handed) becomes the actor's (cm, x forward, y right, z up).
// When the file is missing or unreadable a procedural placeholder stands in:
//   Ownship > Fuselage, Glass, CockpitFrame, Mast, RotorDisc,
//             MR_Hub > MR_Blade1..4 (> MR_Blade<k>_Mesh), Swashplate, Servo_Fwd/Left/Right/Tail,
//             TR_Hub > TR_Blades, Cyclic, Collective, Pedal_Left, Pedal_Right, Skids,
//             Searchlight > SearchlightBeam, LandingLight, Nav_Left/Right/Tail, Strobe_Top/Left/Right
#pragma once

#include "AzosHostState.h"
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "AzosHelicopter.generated.h"

class FAzosGltf;
class UCesiumGlobeAnchorComponent;
class UMeshComponent;
class UProceduralMeshComponent;
class UTexture2D;
class UInstancedStaticMeshComponent;
class UPointLightComponent;
class USpotLightComponent;
class UMaterialInstanceDynamic;
class UAzosRotorSynth;
class ACesiumGeoreference;

UCLASS()
class AAzosHelicopter : public AActor
{
	GENERATED_BODY()

public:
	AAzosHelicopter();

	/**
	 * Place and animate from the host state at time Now (FPlatformTime seconds), extrapolating from
	 * the last host frame with its rates. GeoidM: ellipsoid height of mean sea level here.
	 * GroundEllipsoidM: terrain under the aircraft (NaN when unknown) for the downwash dust.
	 */
	void ApplyHostState(const FAzosHostState& S, double Now, double GeoidM, double GroundEllipsoidM, float DeltaSeconds);
	/** Cockpit view: hide the outside of the fuselage, show the cockpit frame. */
	void SetCockpitView(bool bInCockpit);
	/** Camera position for the effects that face it, and the sound level. */
	void SetViewer(const FVector& CameraLocation);
	void SetSoundEnabled(bool bEnabled);
	/** Loudness of the rotor and engine sound, 0..1 (the menu's volume). */
	void SetVolume(float InVolume) { Volume = FMath::Clamp(InVolume, 0.0f, 1.0f); }
	void SetWetness(float Wetness);

	/** Pilot's eye in the actor's frame (cm), from the host's View Control. */
	FVector GetEyeLocal() const { return EyeLocal; }
	/** Extrapolated position: longitude, latitude, metres above mean sea level. */
	FVector GetLonLatMsl() const { return LonLatMsl; }
	double GetTrueHeadingDeg() const { return HeadingDeg; }
	double GetRotorNrPct() const { return NrPct; }
	/** True when the glTF model is shown (false: the placeholder). */
	bool HasGltfModel() const { return bGltf; }
	/** The glTF cockpit's screens for live displays: page ("pfd", "nd", "eng", "cas") and mesh (the standby shows "pfd" too). */
	TArray<TPair<FString, UMeshComponent*>> GetScreens() const;

protected:
	virtual void BeginPlay() override;

private:
	USceneComponent* Node(const TCHAR* Name, USceneComponent* Parent, const FVector& LocationM, const FRotator& Rotation = FRotator::ZeroRotator);
	UProceduralMeshComponent* MeshNode(const TCHAR* Name, USceneComponent* Parent, const FVector& LocationM = FVector::ZeroVector);
	void BuildModel();
	/** The procedural placeholder (no glTF file). */
	void BuildPlaceholder();
	/** Parts shared by both models: rotor disc, searchlight, landing light, dust, haze, sound. */
	void BuildCommon();
	/** The glTF model (false when the file is missing or lacks the articulated nodes). */
	bool BuildGltfModel();
	void BuildGltfMaterials(const FAzosGltf& G);
	void BuildGltfNodes(const FAzosGltf& G, int32 RootNode);
	/** Light components at the glTF lamp nodes, with their bulbs. */
	void BuildGltfLamps();
	void ApplyParts(const FAzosHostState& S, double Now);
	void ApplyGltfParts(const FAzosHostState& S, double Now);
	void ApplyLights(const FAzosHostState& S, double Now);
	/** A glTF node's component (nullptr when the file has no such node). */
	USceneComponent* GltfNode(const TCHAR* Name) const;
	/** A glTF node's rest pose with a rotation (Unreal frame) after it and an offset (cm, parent frame). */
	void SetJoint(USceneComponent* C, const FQuat& Joint, const FVector& OffsetCm = FVector::ZeroVector) const;
	void UpdateDust(const FAzosHostState& S, double GroundEllipsoidM, float DeltaSeconds);
	void UpdateHaze(const FAzosHostState& S);

	UPROPERTY(VisibleAnywhere)
	USceneComponent* Ownship = nullptr;
	UPROPERTY(VisibleAnywhere)
	UCesiumGlobeAnchorComponent* GlobeAnchor = nullptr;

	UPROPERTY()
	UProceduralMeshComponent* Fuselage = nullptr;
	UPROPERTY()
	UProceduralMeshComponent* Glass = nullptr;
	UPROPERTY()
	UProceduralMeshComponent* CockpitFrame = nullptr;
	UPROPERTY()
	UProceduralMeshComponent* RotorDisc = nullptr;
	UPROPERTY()
	USceneComponent* MainHub = nullptr;
	UPROPERTY()
	TArray<USceneComponent*> BladeRoots;
	UPROPERTY()
	TArray<UProceduralMeshComponent*> BladeMeshes;
	UPROPERTY()
	USceneComponent* Swashplate = nullptr;
	UPROPERTY()
	TArray<USceneComponent*> ServoRods;
	UPROPERTY()
	USceneComponent* TailHub = nullptr;
	UPROPERTY()
	USceneComponent* Cyclic = nullptr;
	UPROPERTY()
	USceneComponent* Collective = nullptr;
	UPROPERTY()
	USceneComponent* PedalLeft = nullptr;
	UPROPERTY()
	USceneComponent* PedalRight = nullptr;
	UPROPERTY()
	USceneComponent* Skids = nullptr;
	UPROPERTY()
	USceneComponent* Searchlight = nullptr;
	UPROPERTY()
	USpotLightComponent* SearchlightBeam = nullptr;
	UPROPERTY()
	USpotLightComponent* LandingLight = nullptr;
	UPROPERTY()
	UProceduralMeshComponent* Bulbs = nullptr;
	UPROPERTY()
	TArray<UTexture2D*> GltfTextures;
	UPROPERTY()
	TArray<UMaterialInstanceDynamic*> GltfMaterials; // per glTF material, then one per bulb

	// glTF model: components by node name, rest poses (Unreal frame), articulated nodes
	bool bGltf = false;
	TMap<FString, USceneComponent*> GltfByName;
	TMap<const USceneComponent*, FTransform> GltfRest;
	TMap<FString, UMaterialInstanceDynamic*> GltfBulbs; // own material per lamp bulb (also in GltfMaterials)
	struct FPanelLamp
	{
		UMaterialInstanceDynamic* Material = nullptr; // its own (also in GltfMaterials)
		FLinearColor Off = FLinearColor::Black;      // the model's colour: dark
		FLinearColor On = FLinearColor::White;
		bool bWarning = false;                       // MASTER WARNING (flashes), else MASTER CAUTION
	};
	TArray<FPanelLamp> GltfPanelLamps;           // the panel's master lamps (a model without them: none)
	struct FGltfBlade
	{
		USceneComponent* Flap = nullptr;
		USceneComponent* Flexbeam = nullptr;
		USceneComponent* Lag = nullptr;
		USceneComponent* Pitch = nullptr;
		USceneComponent* Blade = nullptr;    // hidden while the blur disc turns
		USceneComponent* HornTip = nullptr;
		USceneComponent* PitchLink = nullptr;
	};
	TArray<FGltfBlade> GltfBlades;
	USceneComponent* GltfHub = nullptr;
	USceneComponent* GltfSwashStationary = nullptr;
	USceneComponent* GltfSwashRotating = nullptr;
	TArray<USceneComponent*> GltfServoRods;      // forward, left, right, tail
	USceneComponent* GltfTailHub = nullptr;
	TArray<USceneComponent*> GltfTailBlades;
	TArray<USceneComponent*> GltfSkids;          // left, right
	TArray<USceneComponent*> GltfCrosstubes;
	TArray<double> GltfCrosstubeM;               // rest length of each cross tube, m
	TArray<USceneComponent*> GltfCyclics;
	TArray<USceneComponent*> GltfCollectives;
	TArray<USceneComponent*> GltfPedals;         // left seat l, r, right seat l, r
	TArray<USceneComponent*> GltfEngSwitches;    // engine 1, 2 control switches (a model without them: none)
	USceneComponent* GltfPilot = nullptr;
	FVector HazeLocal[2] = { FVector(-230.0, -65.0, 135.0), FVector(-230.0, 65.0, 135.0) };

	/** Aircraft lamps: light, kind and bulb (a section of Bulbs, or a glTF bulb material). */
	enum class ELamp : uint8
	{
		Nav,
		Beacon,
		Strobe
	};
	struct FLamp
	{
		UPointLightComponent* Light = nullptr;
		ELamp Kind = ELamp::Nav;
		int32 Section = INDEX_NONE;
		UMaterialInstanceDynamic* Bulb = nullptr;
	};
	TArray<FLamp> Lamps;
	UMaterialInstanceDynamic* LandingLens = nullptr;
	UPROPERTY()
	UInstancedStaticMeshComponent* Dust = nullptr;
	UPROPERTY()
	UInstancedStaticMeshComponent* Haze = nullptr;
	UPROPERTY()
	UAzosRotorSynth* Sound = nullptr;
	UPROPERTY()
	TArray<UMaterialInstanceDynamic*> PaintMaterials;

	// Rest positions of animated nodes (cm), for offsets
	FVector SwashRest = FVector::ZeroVector;
	TArray<FVector> ServoRest;
	FVector PedalLeftRest = FVector::ZeroVector;
	FVector PedalRightRest = FVector::ZeroVector;
	FVector SkidsRest = FVector::ZeroVector;
	FVector EyeLocal = FVector(190.0, 45.0, 45.0);

	FVector LonLatMsl = FVector::ZeroVector;
	double HeadingDeg = 0.0;
	double NrPct = 0.0;
	FVector Viewer = FVector::ZeroVector;
	bool bCockpit = false;
	bool bHaveDiscMaterial = false;
	bool bSound = true;
	float Volume = 1.0f;

	struct FPuff
	{
		FVector Location;
		FVector Velocity;
		float Age = 0.0f;
		float Life = 0.0f;
		float Size0 = 0.0f;
	};
	TArray<FPuff> Puffs;
	float DustSpawnDebt = 0.0f;
};
