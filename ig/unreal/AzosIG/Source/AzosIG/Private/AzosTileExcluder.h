// Maximum load distance of a tileset: tiles whose bounds lie wholly farther than a distance from
// the camera are neither loaded nor drawn. Part of the low-tile Google profile (fewer billed tile
// requests); the ground beyond the distance stays empty. Design: docs/design/google-tiles-budget.md.
#pragma once

#include "CesiumTileExcluder.h"
#include "CoreMinimal.h"

#include "AzosTileExcluder.generated.h"

UCLASS()
class UAzosTileExcluder : public UCesiumTileExcluder
{
	GENERATED_BODY()

public:
	/** Distance beyond which tiles are left out, cm (0: none). */
	double MaxDistanceCm = 0.0;
	/** The camera, Unreal world frame; the director sets it every frame. */
	FVector Viewer = FVector::ZeroVector;
	/** Tiles looked at and left out since the last ResetCounts (the stats line). */
	int64 Checked = 0;
	int64 Excluded = 0;
	double NearestCm = 0.0;  // of the tiles looked at: nearest bound and largest radius
	double LargestCm = 0.0;
	void ResetCounts()
	{
		Checked = Excluded = 0;
		NearestCm = LargestCm = 0.0;
	}

	virtual bool ShouldExclude_Implementation(const UCesiumTile* Tile) override;
};
