// The FMS route in the picture (docs/icd/cigi-ig.md, "Route"): the path the flight computers fly, as
// the simulator sends it (the route itself, or the way round or over the obstacles). The legs are
// lines along the Earth at the points' altitudes, the fly-by turns arcs of the radius the FMS plans
// (the leg ends where the turn starts), each point a small diamond, each route waypoint a thin line
// down to the terrain. White legs, the active leg and its point magenta (as the navigation display),
// the planner's avoidance points amber; a replan dims it all until the new path is complete.
//
// The lines keep about the same width on the screen near and far (thicker with distance, within
// limits), and are drawn as a display draws them (M_AzosOverlay): unlit, the same by day and by night.
// No collision and no shadow: the IG's traces never see them.
#pragma once

#include "AzosScene.h"
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "AzosRoute.generated.h"

class ACesiumGeoreference;
class UMaterialInstanceDynamic;
class UProceduralMeshComponent;

UCLASS()
class AAzosRoute : public AActor
{
	GENERATED_BODY()

public:
	AAzosRoute();

	/** One point of the route in the IG's frame: longitude, latitude (deg), height above the ellipsoid (m). */
	struct FPoint
	{
		FVector LonLatH = FVector::ZeroVector;
		float TurnRadiusM = 0.0f;
		uint8 Type = AzosScene::WptFlyBy;
		uint8 PlanFlags = 0;
		uint8 Waypoint = 0;
	};
	/** Build the route's geometry (legs, turns, points) for these points; Serial names the set. */
	void SetRoute(const ACesiumGeoreference* Geo, const TArray<FPoint>& Points, uint32 Serial);
	/** The leg flown leads to point Active (from the one before, its turn included; to point 0 from
	 *  the Aircraft, Unreal, when given); a replan dims the route. True when that changes the drawing. */
	bool SetState(int32 Active, bool bReplan, const FVector* Aircraft);
	/** Whether point K has a line down to the terrain (a route waypoint, not a planner's point), and where. */
	bool GroundWanted(int32 K, double& OutLat, double& OutLon) const;
	/** The terrain under point K (m above the ellipsoid): its line down ends there. True when it moved. */
	bool SetGround(int32 K, double GroundEllM);
	/** Make the lines for a camera at Eye with a horizontal field of view over ViewWidthPx pixels. */
	void UpdateForCamera(const ACesiumGeoreference* Geo, const FVector& Eye, double FovDeg, double ViewWidthPx);

	uint32 GetSerial() const { return Serial; }
	int32 NumPoints() const { return Points.Num(); }
	bool HasRoute() const { return Points.Num() >= 2; }
	void Clear();

private:
	enum EStyle : uint8
	{
		StyleLeg,
		StyleActive,
		StyleAvoid,
		StyleDrop,
		StyleCount
	};
	struct FLine
	{
		FVector A = FVector::ZeroVector; // longitude, latitude, height (ellipsoid)
		FVector B = FVector::ZeroVector;
		int32 Leg = 0;                   // the leg it belongs to (leads to that point), -1: a line down
		float WidthPx = 0.0f;
	};
	struct FMark
	{
		FVector At = FVector::ZeroVector;
		int32 Point = 0;
	};
	EStyle LineStyle(const FLine& L) const;
	EStyle MarkStyle(const FMark& M) const;
	void MakeMaterials();

	UPROPERTY()
	UProceduralMeshComponent* Mesh = nullptr;
	UPROPERTY()
	TArray<UMaterialInstanceDynamic*> Materials; // by EStyle, and the dimmed ones after them
	TArray<FPoint> Points;
	TArray<FLine> Lines;
	TArray<FMark> Marks;
	TArray<double> Ground;   // m above the ellipsoid under each point (NaN: not traced yet)
	uint32 Serial = 0;
	int32 Active = -1;
	bool bReplan = false;
	bool bHaveFrom = false;
	FVector From = FVector::ZeroVector;
};
