// Procedural geometry for the placeholder helicopter. See AzosMeshBuilder.h.
#include "AzosMeshBuilder.h"

#include "AzosIG.h"
#include "Materials/MaterialInterface.h"

int32 FAzosMeshBuilder::Vertex(const FVector& P, const FVector& N, const FVector2D& UV)
{
	Positions.Add(P);
	Normals.Add(N.GetSafeNormal());
	UVs.Add(UV);
	return Positions.Num() - 1;
}

void FAzosMeshBuilder::Triangle(int32 A, int32 B, int32 C)
{
	Indices.Add(A);
	Indices.Add(B);
	Indices.Add(C);
}

void FAzosMeshBuilder::Quad(const FVector& A, const FVector& B, const FVector& C, const FVector& D, const FVector& N)
{
	const int32 I0 = Vertex(A, N, FVector2D(0, 0));
	const int32 I1 = Vertex(B, N, FVector2D(1, 0));
	const int32 I2 = Vertex(C, N, FVector2D(1, 1));
	const int32 I3 = Vertex(D, N, FVector2D(0, 1));
	Triangle(I0, I1, I2);
	Triangle(I0, I2, I3);
}

void FAzosMeshBuilder::Box(const FVector& Center, const FVector& Half, const FRotator& Rotation)
{
	const FTransform T(Rotation, Center);
	auto P = [&](double X, double Y, double Z) { return T.TransformPosition(FVector(X * Half.X, Y * Half.Y, Z * Half.Z)); };
	auto N = [&](double X, double Y, double Z) { return T.TransformVectorNoScale(FVector(X, Y, Z)); };
	Quad(P(1, -1, -1), P(1, 1, -1), P(1, 1, 1), P(1, -1, 1), N(1, 0, 0));
	Quad(P(-1, 1, -1), P(-1, -1, -1), P(-1, -1, 1), P(-1, 1, 1), N(-1, 0, 0));
	Quad(P(-1, 1, -1), P(1, 1, -1), P(1, 1, 1), P(-1, 1, 1), N(0, 1, 0));
	Quad(P(1, -1, -1), P(-1, -1, -1), P(-1, -1, 1), P(1, -1, 1), N(0, -1, 0));
	Quad(P(-1, -1, 1), P(1, -1, 1), P(1, 1, 1), P(-1, 1, 1), N(0, 0, 1));
	Quad(P(-1, 1, -1), P(1, 1, -1), P(1, -1, -1), P(-1, -1, -1), N(0, 0, -1));
}

void FAzosMeshBuilder::Ellipsoid(const FVector& Center, const FVector& Radii, int32 Rings, int32 Segments)
{
	const int32 Base = Positions.Num();
	for (int32 R = 0; R <= Rings; ++R)
	{
		const double Theta = PI * R / Rings; // from +Z down to -Z
		for (int32 S = 0; S <= Segments; ++S)
		{
			const double Phi = 2.0 * PI * S / Segments;
			const FVector U(FMath::Sin(Theta) * FMath::Cos(Phi), FMath::Sin(Theta) * FMath::Sin(Phi), FMath::Cos(Theta));
			const FVector P = Center + U * Radii;
			const FVector N(U.X / Radii.X, U.Y / Radii.Y, U.Z / Radii.Z);
			Vertex(P, N, FVector2D(static_cast<double>(S) / Segments, static_cast<double>(R) / Rings));
		}
	}
	for (int32 R = 0; R < Rings; ++R)
	{
		for (int32 S = 0; S < Segments; ++S)
		{
			const int32 A = Base + R * (Segments + 1) + S;
			const int32 B = A + Segments + 1;
			Triangle(A, B, A + 1);
			Triangle(A + 1, B, B + 1);
		}
	}
}

void FAzosMeshBuilder::Cylinder(const FVector& P0, const FVector& P1, double R0, double R1, int32 Segments, bool bCaps)
{
	const FVector Axis = (P1 - P0).GetSafeNormal();
	FVector U, V;
	Axis.FindBestAxisVectors(U, V);
	const int32 Base = Positions.Num();
	const double Slope = (R0 - R1) / FMath::Max((P1 - P0).Size(), UE_KINDA_SMALL_NUMBER);
	for (int32 S = 0; S <= Segments; ++S)
	{
		const double A = 2.0 * PI * S / Segments;
		const FVector Radial = U * FMath::Cos(A) + V * FMath::Sin(A);
		const FVector N = Radial + Axis * Slope;
		Vertex(P0 + Radial * R0, N, FVector2D(static_cast<double>(S) / Segments, 0));
		Vertex(P1 + Radial * R1, N, FVector2D(static_cast<double>(S) / Segments, 1));
	}
	for (int32 S = 0; S < Segments; ++S)
	{
		const int32 A = Base + 2 * S;
		Triangle(A, A + 2, A + 1);
		Triangle(A + 1, A + 2, A + 3);
	}
	if (!bCaps)
	{
		return;
	}
	for (int32 End = 0; End < 2; ++End)
	{
		const FVector C = End == 0 ? P0 : P1;
		const double R = End == 0 ? R0 : R1;
		const FVector N = End == 0 ? -Axis : Axis;
		const int32 Mid = Vertex(C, N, FVector2D(0.5, 0.5));
		const int32 Ring = Positions.Num();
		for (int32 S = 0; S <= Segments; ++S)
		{
			const double A = 2.0 * PI * S / Segments;
			Vertex(C + (U * FMath::Cos(A) + V * FMath::Sin(A)) * R, N, FVector2D(0.5 + 0.5 * FMath::Cos(A), 0.5 + 0.5 * FMath::Sin(A)));
		}
		for (int32 S = 0; S < Segments; ++S)
		{
			Triangle(Mid, Ring + S, Ring + S + 1);
		}
	}
}

void FAzosMeshBuilder::Tube(const FVector& Center, const FVector& Axis, double InnerR, double OuterR, double Width, int32 Segments)
{
	const FVector A = Axis.GetSafeNormal();
	const FVector H = A * (0.5 * Width);
	Cylinder(Center - H, Center + H, OuterR, OuterR, Segments, false);
	Cylinder(Center - H, Center + H, InnerR, InnerR, Segments, false);
	FVector U, V;
	A.FindBestAxisVectors(U, V);
	for (int32 Side = 0; Side < 2; ++Side)
	{
		const FVector Off = Side == 0 ? -H : H;
		const FVector N = Side == 0 ? -A : A;
		for (int32 S = 0; S < Segments; ++S)
		{
			const double A0 = 2.0 * PI * S / Segments, A1 = 2.0 * PI * (S + 1) / Segments;
			const FVector R0 = U * FMath::Cos(A0) + V * FMath::Sin(A0);
			const FVector R1 = U * FMath::Cos(A1) + V * FMath::Sin(A1);
			Quad(Center + Off + R0 * InnerR, Center + Off + R0 * OuterR, Center + Off + R1 * OuterR, Center + Off + R1 * InnerR, N);
		}
	}
}

void FAzosMeshBuilder::Disc(const FVector& Center, double Radius, int32 Segments)
{
	const int32 Mid = Vertex(Center, FVector::UpVector, FVector2D(0.5, 0.5));
	const int32 Ring = Positions.Num();
	for (int32 S = 0; S <= Segments; ++S)
	{
		const double A = 2.0 * PI * S / Segments;
		Vertex(Center + FVector(FMath::Cos(A), FMath::Sin(A), 0.0) * Radius, FVector::UpVector,
			FVector2D(0.5 + 0.5 * FMath::Cos(A), 0.5 + 0.5 * FMath::Sin(A)));
	}
	for (int32 S = 0; S < Segments; ++S)
	{
		Triangle(Mid, Ring + S, Ring + S + 1);
	}
}

void FAzosMeshBuilder::Blade(double RootX, double TipX, double RootChord, double TipChord, double Thickness)
{
	// Leading edge on -Y (the blade root frames of AAzosHelicopter turn the blade towards -Y).
	const double T = 0.5 * Thickness;
	const FVector R0(RootX, -0.35 * RootChord, 0), R1(RootX, 0.65 * RootChord, 0);
	const FVector T0(TipX, -0.35 * TipChord, 0), T1(TipX, 0.65 * TipChord, 0);
	const FVector Up(0, 0, T);
	Quad(R0 + Up, T0 + Up, T1 + Up, R1 + Up, FVector::UpVector);
	Quad(R1 - Up, T1 - Up, T0 - Up, R0 - Up, -FVector::UpVector);
	Quad(R0 - Up, T0 - Up, T0 + Up, R0 + Up, -FVector::RightVector);
	Quad(R1 + Up, T1 + Up, T1 - Up, R1 - Up, FVector::RightVector);
	Quad(T0 - Up, T1 - Up, T1 + Up, T0 + Up, FVector::ForwardVector);
}

void FAzosMeshBuilder::Commit(UProceduralMeshComponent* Mesh, int32 SectionIndex, UMaterialInterface* Material) const
{
	if (Mesh == nullptr || IsEmpty())
	{
		return;
	}
	const int32 N = Positions.Num();
	TArray<FVector> P;
	TArray<FVector> Nrm;
	TArray<FVector2D> UV;
	TArray<int32> Tri;
	P.Reserve(2 * N);
	Nrm.Reserve(2 * N);
	UV.Reserve(2 * N);
	Tri.Reserve(2 * Indices.Num());
	for (int32 Pass = 0; Pass < 2; ++Pass)
	{
		for (int32 I = 0; I < N; ++I)
		{
			P.Add(Positions[I] * AzosIG::CmPerM);
			Nrm.Add(Pass == 0 ? Normals[I] : -Normals[I]);
			UV.Add(UVs[I]);
		}
	}
	for (int32 I = 0; I < Indices.Num(); I += 3)
	{
		Tri.Add(Indices[I]);
		Tri.Add(Indices[I + 1]);
		Tri.Add(Indices[I + 2]);
		Tri.Add(N + Indices[I]);
		Tri.Add(N + Indices[I + 2]);
		Tri.Add(N + Indices[I + 1]);
	}
	Mesh->CreateMeshSection_LinearColor(SectionIndex, P, Tri, Nrm, UV, TArray<FLinearColor>(), TArray<FProcMeshTangent>(), false);
	if (Material != nullptr)
	{
		Mesh->SetMaterial(SectionIndex, Material);
	}
}
