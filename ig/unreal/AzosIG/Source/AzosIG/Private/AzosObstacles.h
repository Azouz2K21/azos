// The simulator's obstacles and the mission destination in the picture (docs/icd/cigi-ig.md,
// "Obstacles"): one actor each, placed with a Cesium globe anchor at the centre of its bottom and
// turned to its heading. Blocks, walls and a channel's walls and roof are boxes, cylinders are
// cylinders, in a light concrete; the obstacle of the flight computers' proximity alert, and the
// one hit, turn red. An obstacle that stands on the ground is drawn down to the IG's terrain under
// it (traced as the tiles load), its top where the simulator has it. The destination is a small
// marker on the terrain: a yellow ring with a pole.
//
// The meshes have no collision: the IG's own traces (terrain, buildings, the hull) never see them;
// the simulator decides about obstacle collisions itself. The cameras are kept out of them with
// their geometry (AzosScene::SegmentEntry).
#pragma once

#include "AzosScene.h"
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "AzosObstacles.generated.h"

class UCesiumGlobeAnchorComponent;
class UMaterialInstanceDynamic;
class UStaticMeshComponent;

UCLASS()
class AAzosObstacle : public AActor
{
	GENERATED_BODY()

public:
	AAzosObstacle();

	/** Place and size it: the centre of its bottom (lat, lon, m above the ellipsoid), its heading from
	 *  true north, the shape; Below: how far the drawing goes under the bottom (to the IG's terrain). */
	void Set(double Lat, double Lon, double BottomEllM, double YawDeg, const AzosScene::FObstacleShape& Shape, double BelowM);
	/** The destination marker instead of an obstacle. */
	void SetMarker(double Lat, double Lon, double GroundEllM);
	/** Red (the proximity alert, or hit) or concrete. */
	void SetAlert(bool bOn);
	/** A point (Unreal, cm) in the obstacle's own frame, m: x along its heading, y across, z up from
	 *  the bottom of the drawing. */
	void ToLocal(const FVector& World, double Out[3]) const;
	/** The other way: a point of its own frame (m) in Unreal (cm). */
	FVector FromLocal(const double In[3]) const;
	/** The shape as drawn (its height includes the part down to the terrain). */
	const AzosScene::FObstacleShape& Drawn() const { return DrawnShape; }
	bool IsMarker() const { return bMarker; }

	// what the drawing was made from: the director compares it with the host's slot
	double Lat = 0.0;
	double Lon = 0.0;
	double BottomEllM = 0.0;
	double YawDeg = 0.0;
	AzosScene::FObstacleShape Shape {};
	double BelowM = 0.0;
	double NextGroundCheck = 0.0;  // wall time of the next trace of the terrain under it
	bool bGroundFound = false;

private:
	UPROPERTY()
	UCesiumGlobeAnchorComponent* Anchor = nullptr;
	UPROPERTY()
	UStaticMeshComponent* Body = nullptr;
	UPROPERTY()
	UStaticMeshComponent* Pole = nullptr;
	UPROPERTY()
	UMaterialInstanceDynamic* Concrete = nullptr;
	UPROPERTY()
	UMaterialInstanceDynamic* Red = nullptr;
	AzosScene::FObstacleShape DrawnShape {};
	bool bMarker = false;
	bool bAlert = false;
};
