// See AzosTileExcluder.h.
#include "AzosTileExcluder.h"

#include "CesiumTile.h"

bool UAzosTileExcluder::ShouldExclude_Implementation(const UCesiumTile* Tile)
{
	if (MaxDistanceCm <= 0.0 || Tile == nullptr)
	{
		return false;
	}
	// nearest point of the tile's bounding sphere (the tile's bounds in Unreal's world frame)
	const double Gap = FVector::Dist(Tile->Bounds.Origin, Viewer) - Tile->Bounds.SphereRadius;
	NearestCm = Checked == 0 ? Gap : FMath::Min(NearestCm, Gap);
	LargestCm = FMath::Max(LargestCm, static_cast<double>(Tile->Bounds.SphereRadius));
	++Checked;
	const bool bOut = Gap > MaxDistanceCm;
	Excluded += bOut ? 1 : 0;
	return bOut;
}
