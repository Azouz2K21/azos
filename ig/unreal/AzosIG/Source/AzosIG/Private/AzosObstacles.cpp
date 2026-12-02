// See AzosObstacles.h.
#include "AzosObstacles.h"

#include "AzosAssets.h"
#include "AzosIG.h"
#include "CesiumGlobeAnchorComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Materials/MaterialInstanceDynamic.h"

namespace
{
	using AzosIG::CmPerM;
	const TCHAR* const CubeMesh = TEXT("/Engine/BasicShapes/Cube.Cube");         // 1 m, centred
	const TCHAR* const CylinderMesh = TEXT("/Engine/BasicShapes/Cylinder.Cylinder"); // 1 m across and high, centred
	const FLinearColor ConcreteColor(0.50f, 0.49f, 0.46f); // light concrete, as the ground station's 3D view
	constexpr float ConcreteRoughness = 0.9f;
	const FLinearColor AlertColor(0.80f, 0.07f, 0.04f);
	constexpr float AlertRoughness = 0.6f;
	const FLinearColor LampColor(1.0f, 0.10f, 0.04f);   // the obstruction light on top: seen at dusk and night
	constexpr float LampGlow = 40.0f;
	constexpr double LampM = 0.5;
	const FLinearColor MarkerColor(1.0f, 0.78f, 0.10f);
	constexpr float MarkerGlow = 6.0f;
	constexpr double MarkerRadiusM = 3.0;               // the ring on the ground
	constexpr double MarkerThickM = 0.12;
	constexpr double PoleRadiusM = 0.08;
	constexpr double PoleM = 5.0;
}

AAzosObstacle::AAzosObstacle()
{
	PrimaryActorTick.bCanEverTick = false;
	USceneComponent* Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	SetRootComponent(Root);
	Anchor = CreateDefaultSubobject<UCesiumGlobeAnchorComponent>(TEXT("Anchor"));
	Anchor->SetAdjustOrientationForGlobeWhenMoving(false);
	Body = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Body"));
	Body->SetupAttachment(Root);
	Pole = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Pole"));
	Pole->SetupAttachment(Root);
	for (UStaticMeshComponent* C : { Body, Pole })
	{
		C->SetCollisionEnabled(ECollisionEnabled::NoCollision); // the IG's traces never see them
		C->SetCanEverAffectNavigation(false);
	}
	Pole->SetVisibility(false);
}

void AAzosObstacle::Set(double InLat, double InLon, double InBottomEllM, double InYawDeg, const AzosScene::FObstacleShape& InShape, double InBelowM)
{
	Lat = InLat;
	Lon = InLon;
	BottomEllM = InBottomEllM;
	YawDeg = InYawDeg;
	Shape = InShape;
	BelowM = FMath::Max(0.0, InBelowM);
	bMarker = false;
	if (Concrete == nullptr)
	{
		Concrete = AzosAssets::Paint(this, ConcreteColor, ConcreteRoughness);
		Red = AzosAssets::Paint(this, AlertColor, AlertRoughness);
	}
	const bool bRound = Shape.Shape == AzosScene::EObstacleShape::Cylinder;
	Body->SetStaticMesh(AzosAssets::EngineMesh(bRound ? CylinderMesh : CubeMesh));
	Body->SetMaterial(0, bAlert ? Red : Concrete);
	const double H = Shape.HeightM + BelowM;
	Body->SetRelativeLocation(FVector(0.0, 0.0, (Shape.HeightM - BelowM) * 0.5 * CmPerM));
	Body->SetRelativeScale3D(FVector(2.0 * Shape.HalfLengthM, 2.0 * Shape.HalfWidthM, H)); // the meshes are 1 m
	// the obstruction light on its top
	Pole->SetStaticMesh(AzosAssets::EngineMesh(CubeMesh));
	if (UMaterialInstanceDynamic* Lamp = AzosAssets::Emissive(this, LampColor, LampGlow))
	{
		Pole->SetMaterial(0, Lamp);
		Pole->SetRelativeLocation(FVector(0.0, 0.0, (Shape.HeightM + LampM * 0.5) * CmPerM));
		Pole->SetRelativeScale3D(FVector(LampM));
		Pole->SetVisibility(Shape.Shape != AzosScene::EObstacleShape::Roof);
	}
	DrawnShape = Shape;
	DrawnShape.HeightM = static_cast<float>(H);
	Anchor->MoveToLongitudeLatitudeHeight(FVector(Lon, Lat, BottomEllM));
	Anchor->SetEastSouthUpRotation(FRotator(0.0, YawDeg - 90.0, 0.0).Quaternion()); // x along the heading
}

void AAzosObstacle::SetMarker(double InLat, double InLon, double GroundEllM)
{
	Lat = InLat;
	Lon = InLon;
	BottomEllM = GroundEllM;
	bMarker = true;
	Body->SetStaticMesh(AzosAssets::EngineMesh(CylinderMesh));
	Pole->SetStaticMesh(AzosAssets::EngineMesh(CylinderMesh));
	UMaterialInstanceDynamic* Glow = AzosAssets::Emissive(this, MarkerColor, MarkerGlow);
	UMaterialInterface* Mat = Glow != nullptr ? static_cast<UMaterialInterface*>(Glow) : AzosAssets::Paint(this, MarkerColor, 0.5f);
	Body->SetMaterial(0, Mat);
	Pole->SetMaterial(0, Mat);
	Body->SetRelativeLocation(FVector(0.0, 0.0, MarkerThickM * 0.5 * CmPerM));
	Body->SetRelativeScale3D(FVector(2.0 * MarkerRadiusM, 2.0 * MarkerRadiusM, MarkerThickM));
	Pole->SetRelativeLocation(FVector(0.0, 0.0, PoleM * 0.5 * CmPerM));
	Pole->SetRelativeScale3D(FVector(2.0 * PoleRadiusM, 2.0 * PoleRadiusM, PoleM));
	Pole->SetVisibility(true);
	DrawnShape = AzosScene::FObstacleShape();
	Anchor->MoveToLongitudeLatitudeHeight(FVector(Lon, Lat, GroundEllM));
	Anchor->SetEastSouthUpRotation(FQuat::Identity);
}

void AAzosObstacle::SetAlert(bool bOn)
{
	if (bOn == bAlert || bMarker || Concrete == nullptr)
	{
		bAlert = bOn;
		return;
	}
	bAlert = bOn;
	Body->SetMaterial(0, bAlert ? Red : Concrete);
}

FVector AAzosObstacle::FromLocal(const double In[3]) const
{
	return GetActorTransform().TransformPositionNoScale(FVector(In[0], In[1], In[2] - BelowM) * CmPerM);
}

void AAzosObstacle::ToLocal(const FVector& World, double Out[3]) const
{
	const FVector L = GetActorTransform().InverseTransformPositionNoScale(World) / CmPerM;
	Out[0] = L.X;
	Out[1] = L.Y;
	Out[2] = L.Z + BelowM;
}
