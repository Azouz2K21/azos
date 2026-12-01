// Sky, sun, fog, clouds, rain and wet surfaces of the image generator, from the host's Celestial
// Sphere, Atmosphere and Weather Control packets (docs/icd/cigi-ig.md).
#pragma once

#include "AzosHostState.h"
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "AzosEnvironment.generated.h"

class ACesiumSunSky;
class ACesiumGeoreference;
class UCesiumGlobeAnchorComponent;
class UExponentialHeightFogComponent;
class UVolumetricCloudComponent;
class UInstancedStaticMeshComponent;
class UPostProcessComponent;
class UMaterialInstanceDynamic;

UCLASS()
class AAzosEnvironment : public AActor
{
	GENERATED_BODY()

public:
	AAzosEnvironment();

	/** Apply the environment packets when they changed; GeoidM: ellipsoid height of mean sea level. */
	void ApplyHostState(const FAzosHostState& S, double GeoidM);
	/** Every frame: rain streaks around the camera. */
	void UpdateCamera(const FVector& CameraLocation, float DeltaSeconds);
	/** Rain 0..1 (for wet surfaces). */
	float GetRain() const { return Rain; }
	/** One line for the HUD. */
	FString Describe() const;

protected:
	virtual void BeginPlay() override;

private:
	void ApplySun(const FAzosHostState& S);
	void ApplyFogAndClouds(const FAzosHostState& S, double GeoidM);

	UPROPERTY(VisibleAnywhere)
	USceneComponent* Root = nullptr;
	UPROPERTY(VisibleAnywhere)
	UCesiumGlobeAnchorComponent* GlobeAnchor = nullptr;
	UPROPERTY(VisibleAnywhere)
	UExponentialHeightFogComponent* Fog = nullptr;
	UPROPERTY(VisibleAnywhere)
	UVolumetricCloudComponent* Clouds = nullptr;
	UPROPERTY(VisibleAnywhere)
	UPostProcessComponent* PostProcess = nullptr;
	UPROPERTY()
	UInstancedStaticMeshComponent* RainDrops = nullptr;
	UPROPERTY()
	UMaterialInstanceDynamic* WetGround = nullptr;
	UPROPERTY()
	ACesiumSunSky* Sun = nullptr;

	uint32 AppliedSerial = 0;
	double AppliedOriginLat = 1000.0;
	double AppliedOriginLon = 1000.0;
	float Rain = 0.0f;
	float WindMps = 0.0f;
	float WindFromDeg = 0.0f;
	float VisibilityM = 0.0f;
	FString Line;

	TArray<FVector> Drops; // world positions, cm
	FVector LastCamera = FVector::ZeroVector;
	bool bHaveLastCamera = false;
};
