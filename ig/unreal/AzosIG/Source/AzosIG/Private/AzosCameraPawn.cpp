// The viewer. See AzosCameraPawn.h.
#include "AzosCameraPawn.h"

#include "Camera/CameraComponent.h"
#include "CesiumGlobeAnchorComponent.h"
#include "CesiumOriginShiftComponent.h"

namespace
{
	constexpr double OriginShiftDistanceCm = 1.0e6; // move the georeference origin after 10 km
}

AAzosCameraPawn::AAzosCameraPawn()
{
	PrimaryActorTick.bCanEverTick = false;
	Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	RootComponent = Root;
	Camera = CreateDefaultSubobject<UCameraComponent>(TEXT("Camera"));
	Camera->SetupAttachment(Root);
	Camera->bUsePawnControlRotation = false;
	Camera->SetFieldOfView(70.0f);
	GlobeAnchor = CreateDefaultSubobject<UCesiumGlobeAnchorComponent>(TEXT("GlobeAnchor"));
	OriginShift = CreateDefaultSubobject<UCesiumOriginShiftComponent>(TEXT("OriginShift"));
	OriginShift->SetMode(ECesiumOriginShiftMode::ChangeCesiumGeoreference);
	OriginShift->SetDistance(OriginShiftDistanceCm);
	bUseControllerRotationPitch = false;
	bUseControllerRotationYaw = false;
	bUseControllerRotationRoll = false;
}

void AAzosCameraPawn::SetView(const FVector& Location, const FRotator& Rotation, float HorizontalFovDeg)
{
	SetActorLocationAndRotation(Location, Rotation, false, nullptr, ETeleportType::TeleportPhysics);
	Camera->SetFieldOfView(HorizontalFovDeg);
}
