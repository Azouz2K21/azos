// The vision camera's picture (docs/icd/cigi-ig.md, "Vision camera"): a scene capture where the
// simulator says the camera is (the left camera of the forward stereo pair: its place, pitch, focal
// length, picture size and rate), monochrome as the cameras are, taken at the camera's frame rate
// while the inset is shown. A Cesium camera with its view keeps the tiles it sees loaded whatever
// the main view looks at.
//
// Layers are drawn over the picture with the camera's projection: the boxes of the obstacles the
// vision computer reports now; another sensor's returns (a lidar's points) can be one more layer
// (SetLayer), projected the same way with FAzosVisionView::Project.
#pragma once

#include "AzosScene.h"
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "Templates/Function.h"

#include "AzosVisionCamera.generated.h"

class UCanvas;
class USceneCaptureComponent2D;
class UTextureRenderTarget2D;

/** Where world points fall in the inset: the camera's pose when the picture was taken and its
 *  pinhole model scaled to the inset. */
struct FAzosVisionView
{
	FTransform Camera = FTransform::Identity; // x forward, y right, z up (Unreal), cm
	double FocalPx = 0.0;                     // focal length in canvas pixels
	FVector2D Origin = FVector2D::ZeroVector; // the inset's top-left corner, canvas pixels
	FVector2D Size = FVector2D::ZeroVector;
	/** The canvas position of a world point (it may lie outside the inset); false when it is not in
	 *  front of the camera. */
	bool Project(const FVector& World, FVector2D& Out) const;
	bool Contains(const FVector2D& P) const
	{
		return P.X >= Origin.X && P.Y >= Origin.Y && P.X <= Origin.X + Size.X && P.Y <= Origin.Y + Size.Y;
	}
};

UCLASS()
class AAzosVisionCamera : public AActor
{
	GENERATED_BODY()

public:
	AAzosVisionCamera();

	/** The camera the host defines; the picture is remade when its size changes. */
	void Configure(const AzosScene::FVisionCamera& Camera);
	/** Follow the ownship (its reference point and axes, Unreal) and take a picture when one is due;
	 *  Hidden are left out of it (the ownship, the drawn route). */
	void Follow(const FTransform& Ownship, double Now, const TArray<AActor*>& Hidden);
	/** No picture while hidden: the capture stops and the Cesium camera goes. */
	void Stop();
	/** The last picture at Rect (canvas pixels), dimmed by Dim (0..1); the view for the layers. */
	bool Draw(UCanvas* Canvas, const FBox2D& Rect, float Dim, FAzosVisionView& OutView) const;
	bool HasPicture() const { return Pictures > 0; }
	const AzosScene::FVisionCamera& GetCamera() const { return Def; }

	/** A layer over the picture (by name: set again to replace it, an empty function removes it). */
	using FLayer = TFunction<void(UCanvas*, const FAzosVisionView&)>;
	void SetLayer(FName Name, FLayer Layer);
	void DrawLayers(UCanvas* Canvas, const FAzosVisionView& View) const;

protected:
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
	void UpdateCesiumCamera(const FVector& Location, const FRotator& Rotation);

	UPROPERTY()
	USceneCaptureComponent2D* Capture = nullptr;
	UPROPERTY()
	UTextureRenderTarget2D* Target = nullptr;
	AzosScene::FVisionCamera Def {};
	double NextPicture = 0.0;
	int64 Pictures = 0;
	FTransform PicturePose = FTransform::Identity;
	int32 CesiumCamera = -1;
	TMap<FName, FLayer> Overlays; // the layers, by name
};
