// Small procedural geometry builder for the placeholder helicopter (boxes, ellipsoids, tapered
// cylinders, tubes, discs). Positions in metres, body axes x forward, y right, z up; converted to
// centimetres when committed. Every triangle is emitted twice (both windings, opposite normals),
// so the result is visible from both sides whatever the engine's front-face convention.
#pragma once

#include "CoreMinimal.h"
#include "ProceduralMeshComponent.h"

class UMaterialInterface;

class FAzosMeshBuilder
{
public:
	void Box(const FVector& Center, const FVector& Half, const FRotator& Rotation = FRotator::ZeroRotator);
	void Ellipsoid(const FVector& Center, const FVector& Radii, int32 Rings = 14, int32 Segments = 24);
	/** Tapered cylinder from P0 (radius R0) to P1 (radius R1), with end caps. */
	void Cylinder(const FVector& P0, const FVector& P1, double R0, double R1, int32 Segments = 16, bool bCaps = true);
	/** Ring between two radii around Axis through Center, Width along the axis (fenestron shroud). */
	void Tube(const FVector& Center, const FVector& Axis, double InnerR, double OuterR, double Width, int32 Segments = 32);
	/** Flat disc normal to +Z with radial UVs (0.5, 0.5 at the centre, 1 at the rim). */
	void Disc(const FVector& Center, double Radius, int32 Segments = 64);
	/** Blade along +X from RootX to TipX: chord along Y, thickness along Z, linear taper. */
	void Blade(double RootX, double TipX, double RootChord, double TipChord, double Thickness);

	bool IsEmpty() const { return Positions.Num() == 0; }
	/** Create mesh section SectionIndex on Mesh (no collision) and assign Material. */
	void Commit(UProceduralMeshComponent* Mesh, int32 SectionIndex, UMaterialInterface* Material) const;

private:
	int32 Vertex(const FVector& P, const FVector& N, const FVector2D& UV = FVector2D::ZeroVector);
	void Triangle(int32 A, int32 B, int32 C);
	void Quad(const FVector& A, const FVector& B, const FVector& C, const FVector& D, const FVector& N);

	TArray<FVector> Positions;
	TArray<FVector> Normals;
	TArray<FVector2D> UVs;
	TArray<int32> Indices;
};
