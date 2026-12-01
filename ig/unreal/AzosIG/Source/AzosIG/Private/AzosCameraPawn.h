// The viewer: a camera that AAzosIGDirector places each frame for the cockpit, chase, orbit, tower
// and free views. Keeps the Cesium georeference origin near it (origin shifting).
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"

#include "AzosCameraPawn.generated.h"

class UCameraComponent;
class UCesiumGlobeAnchorComponent;
class UCesiumOriginShiftComponent;

UCLASS()
class AAzosCameraPawn : public APawn
{
	GENERATED_BODY()

public:
	AAzosCameraPawn();

	void SetView(const FVector& Location, const FRotator& Rotation, float HorizontalFovDeg);
	UCameraComponent* GetCamera() const { return Camera; }

private:
	UPROPERTY(VisibleAnywhere)
	USceneComponent* Root = nullptr;
	UPROPERTY(VisibleAnywhere)
	UCameraComponent* Camera = nullptr;
	UPROPERTY(VisibleAnywhere)
	UCesiumGlobeAnchorComponent* GlobeAnchor = nullptr;
	UPROPERTY(VisibleAnywhere)
	UCesiumOriginShiftComponent* OriginShift = nullptr;
};
