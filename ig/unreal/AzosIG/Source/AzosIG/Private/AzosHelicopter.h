// The ownship: a placeholder procedural helicopter with the final node hierarchy (the glTF model
// from the graphics work can replace the meshes node by node), placed on the globe by a Cesium
// globe anchor and animated from the host's Entity, Rate, Articulated Part and Component Control
// packets (docs/icd/cigi-ig.md). Also owns the aircraft's lights, rotor blur disc, downwash dust,
// exhaust heat haze and procedural sound.
//
// Node names (also the names the glTF model must use):
//   Ownship > Fuselage, Glass, CockpitFrame, Mast, RotorDisc,
//             MR_Hub > MR_Blade1..4 (> MR_Blade<k>_Mesh), Swashplate, Servo_Fwd/Left/Right/Tail,
//             TR_Hub > TR_Blades, Cyclic, Collective, Pedal_Left, Pedal_Right, Skids,
//             Searchlight > SearchlightBeam, LandingLight, Nav_Left/Right/Tail, Strobe_Top/Left/Right
#pragma once

#include "AzosHostState.h"
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "AzosHelicopter.generated.h"

class UCesiumGlobeAnchorComponent;
class UProceduralMeshComponent;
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
	void SetWetness(float Wetness);

	/** Pilot's eye in the actor's frame (cm), from the host's View Control. */
	FVector GetEyeLocal() const { return EyeLocal; }
	/** Extrapolated position: longitude, latitude, metres above mean sea level. */
	FVector GetLonLatMsl() const { return LonLatMsl; }
	double GetTrueHeadingDeg() const { return HeadingDeg; }
	double GetRotorNrPct() const { return NrPct; }

protected:
	virtual void BeginPlay() override;

private:
	USceneComponent* Node(const TCHAR* Name, USceneComponent* Parent, const FVector& LocationM, const FRotator& Rotation = FRotator::ZeroRotator);
	UProceduralMeshComponent* MeshNode(const TCHAR* Name, USceneComponent* Parent, const FVector& LocationM = FVector::ZeroVector);
	void BuildModel();
	void ApplyParts(const FAzosHostState& S, double Now);
	void ApplyLights(const FAzosHostState& S, double Now);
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
	TArray<UPointLightComponent*> NavLights;
	UPROPERTY()
	TArray<UPointLightComponent*> Strobes;
	UPROPERTY()
	UProceduralMeshComponent* Bulbs = nullptr;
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
