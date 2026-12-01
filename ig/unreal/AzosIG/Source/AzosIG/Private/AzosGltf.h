// Minimal reader for the binary glTF 2.0 (.glb) helicopter that tools/export_heli_glb.py writes
// (docs/design/heli-model.md): the node tree with names and rest transforms, indexed triangle
// meshes (POSITION, NORMAL, TEXCOORD_0, COLOR_0), metallic-roughness materials with alpha modes,
// KHR_materials_unlit and embedded images. Skins, morph targets, animations, sparse accessors and
// external buffers are not read. Everything stays in the file's frame and units (metres, y up,
// right-handed); AAzosHelicopter converts to Unreal's.
#pragma once

#include "CoreMinimal.h"

struct FAzosGltfPrimitive
{
	TArray<FVector3f> Positions;
	TArray<FVector3f> Normals;    // empty when the file has none (flat shading is then computed)
	TArray<FVector2f> UVs;        // empty when the file has none
	TArray<FLinearColor> Colors;  // linear; empty when the file has none
	TArray<int32> Indices;        // triangles, counter-clockwise front faces
	int32 Material = INDEX_NONE;
};

struct FAzosGltfMaterial
{
	enum class EAlpha : uint8
	{
		Opaque,
		Mask,
		Blend
	};
	FLinearColor BaseColor = FLinearColor::White; // linear, alpha = opacity
	int32 BaseColorImage = INDEX_NONE;
	float Metallic = 1.0f;
	float Roughness = 1.0f;
	EAlpha Alpha = EAlpha::Opaque;
	float AlphaCutoff = 0.5f;
	bool bDoubleSided = false;
	bool bUnlit = false;
	FLinearColor Emissive = FLinearColor::Black;
};

struct FAzosGltfNode
{
	FString Name;
	int32 Parent = INDEX_NONE;
	TArray<int32> Children;
	FVector Translation = FVector::ZeroVector;
	FQuat Rotation = FQuat::Identity; // x, y, z, w as in the file
	FVector Scale = FVector::OneVector;
	int32 Mesh = INDEX_NONE;
};

class FAzosGltf
{
public:
	/** Read a .glb file. False with a reason when it is missing or not a glTF this reader handles. */
	bool Load(const FString& Path, FString& Error);
	/** Index of the first node with this name, or INDEX_NONE. */
	int32 FindNode(const FString& Name) const;

	TArray<FAzosGltfNode> Nodes;
	TArray<int32> SceneRoots;
	TArray<TArray<FAzosGltfPrimitive>> Meshes;
	TArray<FAzosGltfMaterial> Materials;
	TArray<TArray<uint8>> Images; // encoded (PNG or JPEG)
	int32 TriangleCount = 0;

private:
	TArray<uint8> Bin;
};
