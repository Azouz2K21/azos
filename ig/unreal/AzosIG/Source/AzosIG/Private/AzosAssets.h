// Materials and meshes of the image generator. The project keeps no binary assets in git:
// Scripts/generate_assets.py creates the /Game/AzosIG/Materials at setup; when one is missing the
// engine's BasicShapeMaterial (parameter "Color") stands in and effects that need translucency
// are left out (logged once).
#pragma once

#include "CoreMinimal.h"

class UMaterialInterface;
class UMaterialInstanceDynamic;
class UStaticMesh;

namespace AzosAssets
{
	/** /Game/AzosIG/Materials/<Name>, or nullptr when it was not generated. */
	UMaterialInterface* Generated(const TCHAR* Name);
	/** Engine mesh, e.g. TEXT("/Engine/BasicShapes/Plane.Plane"). */
	UStaticMesh* EngineMesh(const TCHAR* Path);

	/** Opaque paint: M_AzosPaint (Color, Roughness, Metallic, Wetness) or BasicShapeMaterial. */
	UMaterialInstanceDynamic* Paint(UObject* Outer, const FLinearColor& Color, float Roughness = 0.45f, float Metallic = 0.0f);
	/** Tinted canopy glass (M_AzosGlass), or dark paint. */
	UMaterialInstanceDynamic* Glass(UObject* Outer);
	/** Unlit glow for light bulbs (M_AzosEmissive), or nullptr. */
	UMaterialInstanceDynamic* Emissive(UObject* Outer, const FLinearColor& Color, float Intensity);
	/** Lines drawn as a display draws them, the same on the screen by day and night (M_AzosOverlay:
	 *  Color x Intensity is the value shown); without it the glow, else paint. */
	UMaterialInstanceDynamic* Overlay(UObject* Outer, const FLinearColor& Color, float Intensity);
	/** Instance of a generated translucent effect material, or nullptr. */
	UMaterialInstanceDynamic* Effect(UObject* Outer, const TCHAR* Name);
}
