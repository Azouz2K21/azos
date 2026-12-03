// See AzosRoute.h.
#include "AzosRoute.h"

#include "AzosAssets.h"
#include "AzosIG.h"
#include "CesiumGeoreference.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "ProceduralMeshComponent.h"

#include <limits>

namespace
{
	using AzosIG::CmPerM;

	constexpr double LegStepM = 500.0;        // a leg is drawn in pieces of this length (it follows the Earth's curve)
	constexpr double ArcStepDeg = 6.0;        // a turn in steps of this much track change
	constexpr double MinTurnDeg = 1.0;        // the FMS flies a fly-by turn for a track change in this range
	constexpr double MaxTurnDeg = 120.0;
	constexpr double LeadFraction = 0.5;      // the turn starts at most this far into either leg (the FMS's limit)

	// widths on the screen, pixels (a line far away is wider in metres, within the limits)
	constexpr float LegPx = 3.0f;
	constexpr float ActivePx = 5.0f;
	constexpr float DropPx = 1.5f;
	constexpr float MarkPx = 7.0f;            // half the diamond's width
	constexpr double MinRadiusCm = 0.5;
	constexpr double GroundMoveM = 0.5;       // a new trace of the terrain under a point moves its line by more
	constexpr double MaxRadiusCm = 4000.0;
	constexpr double MarkHeightRatio = 1.6;   // the diamond is taller than wide
	constexpr double SplitRatio = 0.5;        // a piece of line is split while longer than this times its distance from the eye
	constexpr int32 MaxSplits = 512;          // (pieces of one line at most)
	constexpr double NearestCm = 50.0;        // (a line through the eye: split down to this)

	// colours as a display shows them (M_AzosOverlay: the linear value before the tone mapper)
	const FLinearColor LegColor(0.80f, 0.82f, 0.85f);
	const FLinearColor ActiveColor(1.0f, 0.05f, 0.75f);  // magenta, as the ground station's navigation display
	const FLinearColor AvoidColor(1.0f, 0.42f, 0.02f);   // amber: a point of the way round or over an obstacle
	const FLinearColor DropColor(0.30f, 0.33f, 0.36f);
	constexpr uint8 PlannerPoints = AzosScene::PlanStart | AzosScene::PlanAvoid | AzosScene::PlanClimb; // no line down
	constexpr float Intensity = 1.0f;
	constexpr float DimFactor = 0.4f;                    // a replan dims the route until the new path is there

	double Lerp(double A, double B, double K) { return A + (B - A) * K; }

	/** Longitude, latitude and height between A and B (the shorter way round in longitude). */
	FVector LerpGeo(const FVector& A, const FVector& B, double K)
	{
		double Dl = B.X - A.X;
		Dl -= Dl > 180.0 ? 360.0 : (Dl < -180.0 ? -360.0 : 0.0);
		return FVector(A.X + Dl * K, Lerp(A.Y, B.Y, K), Lerp(A.Z, B.Z, K));
	}

	/** Unit east, north and up at a point (Unreal axes). */
	void LocalAxes(const ACesiumGeoreference* Geo, const FVector& At, FVector& East, FVector& North, FVector& Up)
	{
		const FMatrix Esu = Geo->ComputeEastSouthUpToUnrealTransformation(At);
		East = Esu.TransformVector(FVector(1, 0, 0)).GetSafeNormal();
		North = -Esu.TransformVector(FVector(0, 1, 0)).GetSafeNormal();
		Up = Esu.TransformVector(FVector(0, 0, 1)).GetSafeNormal();
	}

	/** Triangles of one mesh section; every triangle twice (both windings), as FAzosMeshBuilder. */
	struct FSection
	{
		TArray<FVector> Verts;
		TArray<int32> Tris;
		void Tri(int32 A, int32 B, int32 C)
		{
			Tris.Append({ A, B, C, A, C, B });
		}
		/** A square tube from A (radius Ra) to B (radius Rb), cm. */
		void Tube(const FVector& A, const FVector& B, double Ra, double Rb)
		{
			const FVector D = (B - A).GetSafeNormal();
			if (D.IsNearlyZero())
			{
				return;
			}
			const FVector Ref = FMath::Abs(D.Z) < 0.9 ? FVector::UpVector : FVector::ForwardVector;
			const FVector U = FVector::CrossProduct(D, Ref).GetSafeNormal();
			const FVector V = FVector::CrossProduct(U, D);
			const FVector Dirs[4] = { U, V, -U, -V };
			const int32 Base = Verts.Num();
			for (int32 I = 0; I < 4; ++I)
			{
				Verts.Add(A + Dirs[I] * Ra);
				Verts.Add(B + Dirs[I] * Rb);
			}
			for (int32 I = 0; I < 4; ++I)
			{
				const int32 J = (I + 1) % 4;
				Tri(Base + 2 * I, Base + 2 * I + 1, Base + 2 * J + 1);
				Tri(Base + 2 * I, Base + 2 * J + 1, Base + 2 * J);
			}
		}
		/** A diamond (octahedron) at P, R wide, taller than wide along Up. */
		void Diamond(const FVector& P, double R, const FVector& Up)
		{
			const FVector Side = FVector::CrossProduct(Up, FMath::Abs(Up.Z) < 0.9 ? FVector::UpVector : FVector::ForwardVector).GetSafeNormal();
			const FVector Other = FVector::CrossProduct(Up, Side);
			const int32 Base = Verts.Num();
			Verts.Add(P + Up * R * MarkHeightRatio);
			Verts.Add(P - Up * R * MarkHeightRatio);
			Verts.Add(P + Side * R);
			Verts.Add(P + Other * R);
			Verts.Add(P - Side * R);
			Verts.Add(P - Other * R);
			for (int32 I = 0; I < 4; ++I)
			{
				const int32 A = Base + 2 + I;
				const int32 B = Base + 2 + (I + 1) % 4;
				Tri(Base, A, B);
				Tri(Base + 1, B, A);
			}
		}
	};
}

AAzosRoute::AAzosRoute()
{
	PrimaryActorTick.bCanEverTick = false;
	Mesh = CreateDefaultSubobject<UProceduralMeshComponent>(TEXT("Lines"));
	SetRootComponent(Mesh);
	Mesh->SetCollisionEnabled(ECollisionEnabled::NoCollision); // the IG's traces never see it
	Mesh->SetCanEverAffectNavigation(false);
	Mesh->SetCastShadow(false);
	Mesh->bUseAsyncCooking = true;
}

void AAzosRoute::MakeMaterials()
{
	if (Materials.Num() == 2 * StyleCount)
	{
		return;
	}
	const FLinearColor Colors[StyleCount] = { LegColor, ActiveColor, AvoidColor, DropColor };
	Materials.Reset();
	for (int32 Dim = 0; Dim < 2; ++Dim)
	{
		for (int32 S = 0; S < StyleCount; ++S)
		{
			Materials.Add(AzosAssets::Overlay(this, Colors[S] * (Dim > 0 ? DimFactor : 1.0f), Intensity));
		}
	}
}

void AAzosRoute::Clear()
{
	Points.Reset();
	Lines.Reset();
	Marks.Reset();
	Ground.Reset();
	Serial = 0;
	Active = -1;
	if (Mesh != nullptr)
	{
		Mesh->ClearAllMeshSections();
	}
}

void AAzosRoute::SetRoute(const ACesiumGeoreference* Geo, const TArray<FPoint>& InPoints, uint32 InSerial)
{
	Clear();
	Serial = InSerial;
	Points = InPoints;
	const int32 N = Points.Num();
	Ground.Init(std::numeric_limits<double>::quiet_NaN(), N);
	if (N < 2 || Geo == nullptr)
	{
		return;
	}
	TArray<FVector> W;
	W.SetNum(N);
	for (int32 K = 0; K < N; ++K)
	{
		W[K] = Geo->TransformLongitudeLatitudeHeightPositionToUnreal(Points[K].LonLatH);
	}
	// fly-by turns: the arc from where it leaves the leg before (Entry) to where it joins the next
	// (Exit), in the plane of east and north at the point, its altitude from the legs'
	TArray<bool> bTurn;
	TArray<FVector> Entry, Exit;
	TArray<TArray<FVector>> Arc;
	bTurn.Init(false, N);
	Entry.SetNum(N);
	Exit.SetNum(N);
	Arc.SetNum(N);
	for (int32 K = 1; K + 1 < N; ++K)
	{
		const FPoint& P = Points[K];
		if (P.TurnRadiusM <= 0.0f || P.Type != AzosScene::WptFlyBy)
		{
			continue;
		}
		FVector East, North, Up;
		LocalAxes(Geo, W[K], East, North, Up);
		auto Local = [&](const FVector& X)
		{
			const FVector D = (X - W[K]) / CmPerM;
			return FVector2D(D | East, D | North);
		};
		const FVector2D A = Local(W[K - 1]);
		const FVector2D B = Local(W[K + 1]);
		const double Len1 = A.Size();
		const double Len2 = B.Size();
		if (Len1 <= 0.0 || Len2 <= 0.0)
		{
			continue;
		}
		const FVector2D U1 = -A / Len1;
		const FVector2D U2 = B / Len2;
		const double Cross = U1.X * U2.Y - U1.Y * U2.X; // > 0: a turn to the left
		const double Change = FMath::Atan2(FMath::Abs(Cross), U1 | U2);
		if (Change < FMath::DegreesToRadians(MinTurnDeg) || Change > FMath::DegreesToRadians(MaxTurnDeg))
		{
			continue;
		}
		const double Half = FMath::Tan(0.5 * Change);
		const double Lead = FMath::Min(static_cast<double>(P.TurnRadiusM) * Half, LeadFraction * FMath::Min(Len1, Len2));
		const double R = Lead / Half;
		const double Dir = Cross > 0.0 ? 1.0 : -1.0;
		const FVector2D In = -U1 * Lead;
		const FVector2D ToCentre = Dir > 0.0 ? FVector2D(-U1.Y, U1.X) : FVector2D(U1.Y, -U1.X);
		const FVector2D Centre = In + ToCentre * R;
		const double A0 = FMath::Atan2(In.Y - Centre.Y, In.X - Centre.X);
		const double H0 = Points[K].LonLatH.Z;
		const double H1 = Lerp(Points[K - 1].LonLatH.Z, H0, 1.0 - Lead / Len1);
		const double H2 = Lerp(H0, Points[K + 1].LonLatH.Z, Lead / Len2);
		const int32 Steps = FMath::Max(2, FMath::CeilToInt(FMath::RadiansToDegrees(Change) / ArcStepDeg));
		for (int32 I = 0; I <= Steps; ++I)
		{
			const double F = static_cast<double>(I) / Steps;
			const double Ang = A0 + Dir * Change * F;
			const FVector2D Q = Centre + FVector2D(FMath::Cos(Ang), FMath::Sin(Ang)) * R;
			const FVector U = W[K] + (East * Q.X + North * Q.Y + Up * (Lerp(H1, H2, F) - H0)) * CmPerM;
			Arc[K].Add(Geo->TransformUnrealPositionToLongitudeLatitudeHeight(U));
		}
		bTurn[K] = true;
		Entry[K] = Arc[K][0];
		Exit[K] = Arc[K].Last();
	}
	// the legs, each with the turn it starts with (the FMS flies that turn as part of it)
	for (int32 K = 1; K < N; ++K)
	{
		const FVector S = bTurn[K - 1] ? Exit[K - 1] : Points[K - 1].LonLatH;
		const FVector E = bTurn[K] ? Entry[K] : Points[K].LonLatH;
		const double Len = FVector::Dist(Geo->TransformLongitudeLatitudeHeightPositionToUnreal(S), Geo->TransformLongitudeLatitudeHeightPositionToUnreal(E)) / CmPerM;
		const int32 Pieces = FMath::Clamp(FMath::CeilToInt(Len / LegStepM), 1, 1000);
		for (int32 I = 0; I < Pieces; ++I)
		{
			Lines.Add({ LerpGeo(S, E, static_cast<double>(I) / Pieces), LerpGeo(S, E, static_cast<double>(I + 1) / Pieces), K, LegPx });
		}
		if (bTurn[K - 1])
		{
			const TArray<FVector>& T = Arc[K - 1];
			for (int32 I = 0; I + 1 < T.Num(); ++I)
			{
				Lines.Add({ T[I], T[I + 1], K, LegPx });
			}
		}
	}
	for (int32 K = 0; K < N; ++K)
	{
		Marks.Add({ Points[K].LonLatH, K });
	}
}

bool AAzosRoute::SetState(int32 InActive, bool bInReplan, const FVector* Aircraft)
{
	const bool bChanged = InActive != Active || bInReplan != bReplan || (InActive == 0 && Aircraft != nullptr);
	Active = InActive;
	bReplan = bInReplan;
	bHaveFrom = Aircraft != nullptr;
	From = Aircraft != nullptr ? *Aircraft : FVector::ZeroVector;
	return bChanged;
}

bool AAzosRoute::GroundWanted(int32 K, double& OutLat, double& OutLon) const
{
	if (!Points.IsValidIndex(K) || (Points[K].PlanFlags & PlannerPoints) != 0u)
	{
		return false;
	}
	OutLat = Points[K].LonLatH.Y;
	OutLon = Points[K].LonLatH.X;
	return true;
}

bool AAzosRoute::SetGround(int32 K, double GroundEllM)
{
	if (!Ground.IsValidIndex(K) || (!FMath::IsNaN(Ground[K]) && FMath::Abs(Ground[K] - GroundEllM) < GroundMoveM))
	{
		return false;
	}
	Ground[K] = GroundEllM;
	return true;
}

AAzosRoute::EStyle AAzosRoute::LineStyle(const FLine& L) const
{
	if (L.Leg < 0)
	{
		return StyleDrop;
	}
	return L.Leg == Active ? StyleActive : StyleLeg;
}

AAzosRoute::EStyle AAzosRoute::MarkStyle(const FMark& M) const
{
	if (M.Point == Active)
	{
		return StyleActive;
	}
	return (Points[M.Point].PlanFlags & (AzosScene::PlanAvoid | AzosScene::PlanClimb)) != 0u ? StyleAvoid : StyleLeg;
}

void AAzosRoute::UpdateForCamera(const ACesiumGeoreference* Geo, const FVector& Eye, double FovDeg, double ViewWidthPx)
{
	if (!HasRoute() || Geo == nullptr || ViewWidthPx <= 0.0)
	{
		if (Mesh != nullptr)
		{
			Mesh->ClearAllMeshSections();
		}
		return;
	}
	MakeMaterials();
	// metres a pixel covers per metre of distance, at the middle of the picture
	const double PerPx = 2.0 * FMath::Tan(FMath::DegreesToRadians(0.5 * FMath::Clamp(FovDeg, 5.0, 170.0))) / ViewWidthPx;
	const FVector Origin = Geo->TransformLongitudeLatitudeHeightPositionToUnreal(Points[0].LonLatH);
	SetActorLocationAndRotation(Origin, FQuat::Identity);
	auto At = [&](const FVector& LonLatH) { return Geo->TransformLongitudeLatitudeHeightPositionToUnreal(LonLatH); };
	auto Radius = [&](const FVector& P, float Px) { return FMath::Clamp(0.5 * Px * PerPx * FVector::Dist(P, Eye), MinRadiusCm, MaxRadiusCm); };
	FSection Sections[StyleCount];
	// a line's width follows the distance from the eye along it: a piece that passes near the eye
	// (the leg the aircraft flies, under the chase camera) is cut into pieces short for their distance
	TArray<TPair<FVector, FVector>> Todo;
	auto Line = [&](FSection& Into, const FVector& A, const FVector& B, float Px)
	{
		Todo.Reset();
		Todo.Emplace(A, B);
		int32 Pieces = 0;
		while (Todo.Num() > 0)
		{
			const TPair<FVector, FVector> P = Todo.Pop(EAllowShrinking::No);
			const double Near = FMath::Max(static_cast<double>(FMath::PointDistToSegment(Eye, P.Key, P.Value)), NearestCm);
			if (FVector::Dist(P.Key, P.Value) > SplitRatio * Near && Pieces + Todo.Num() < MaxSplits)
			{
				const FVector Mid = 0.5 * (P.Key + P.Value);
				Todo.Emplace(Mid, P.Value);
				Todo.Emplace(P.Key, Mid);
				continue;
			}
			Into.Tube(P.Key - Origin, P.Value - Origin, Radius(P.Key, Px), Radius(P.Value, Px));
			++Pieces;
		}
	};
	for (const FLine& L : Lines)
	{
		const float Px = LineStyle(L) == StyleActive ? ActivePx : L.WidthPx;
		Line(Sections[LineStyle(L)], At(L.A), At(L.B), Px);
	}
	if (Active == 0 && bHaveFrom)
	{
		// to the first point the FMS flies straight from where the aircraft is (after a new path)
		Line(Sections[StyleActive], From, At(Points[0].LonLatH), ActivePx);
	}
	for (int32 K = 0; K < Points.Num(); ++K)
	{
		if (Ground.IsValidIndex(K) && !FMath::IsNaN(Ground[K]) && Points[K].LonLatH.Z > Ground[K])
		{
			Line(Sections[StyleDrop], At(Points[K].LonLatH), At(FVector(Points[K].LonLatH.X, Points[K].LonLatH.Y, Ground[K])), DropPx);
		}
	}
	for (const FMark& M : Marks)
	{
		const FVector P = At(M.At);
		FVector East, North, Up;
		LocalAxes(Geo, P, East, North, Up);
		Sections[MarkStyle(M)].Diamond(P - Origin, Radius(P, 2.0f * MarkPx), Up);
	}
	for (int32 S = 0; S < StyleCount; ++S)
	{
		if (Sections[S].Verts.Num() == 0)
		{
			Mesh->ClearMeshSection(S);
			continue;
		}
		Mesh->CreateMeshSection(S, Sections[S].Verts, Sections[S].Tris, TArray<FVector>(), TArray<FVector2D>(), TArray<FColor>(),
			TArray<FProcMeshTangent>(), false);
		Mesh->SetMeshSectionVisible(S, true);
		if (Materials.IsValidIndex(S + (bReplan ? StyleCount : 0)) && Materials[S + (bReplan ? StyleCount : 0)] != nullptr)
		{
			Mesh->SetMaterial(S, Materials[S + (bReplan ? StyleCount : 0)]);
		}
	}
}
