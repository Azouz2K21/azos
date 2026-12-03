// See AzosVisionCamera.h.
#include "AzosVisionCamera.h"

#include "AzosIG.h"
#include "CanvasItem.h"
#include "CesiumCamera.h"
#include "CesiumCameraManager.h"
#include "Components/SceneCaptureComponent2D.h"
#include "Engine/Canvas.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Engine/World.h"

namespace
{
	using AzosIG::CmPerM;

	constexpr double NearCm = 10.0;           // a point closer in front of the camera is not projected
	constexpr float AutoExposureSpeed = 8.0f; // the picture's exposure settles within a few pictures (EV/s)
	constexpr int32 MaxPixels = 4095;         // the ICD's 12-bit picture sizes
	constexpr int32 MaxFps = 60;
}

bool FAzosVisionView::Project(const FVector& World, FVector2D& Out) const
{
	const FVector L = Camera.InverseTransformPositionNoScale(World);
	if (L.X < NearCm)
	{
		return false;
	}
	Out = Origin + Size * 0.5 + FVector2D(L.Y / L.X, -L.Z / L.X) * FocalPx;
	return true;
}

AAzosVisionCamera::AAzosVisionCamera()
{
	PrimaryActorTick.bCanEverTick = false;
	Capture = CreateDefaultSubobject<USceneCaptureComponent2D>(TEXT("Capture"));
	SetRootComponent(Capture);
	Capture->bCaptureEveryFrame = false;  // a picture at the camera's rate (Follow)
	Capture->bCaptureOnMovement = false;
	Capture->bAlwaysPersistRenderingState = true; // exposure carried from picture to picture
	Capture->CaptureSource = ESceneCaptureSource::SCS_FinalColorLDR;
	// monochrome cameras (sim/camera_params.h); nothing that needs the frames in between
	FPostProcessSettings& P = Capture->PostProcessSettings;
	P.bOverride_ColorSaturation = true;
	P.ColorSaturation = FVector4(0.0, 0.0, 0.0, 1.0);
	P.bOverride_MotionBlurAmount = true;
	P.MotionBlurAmount = 0.0f;
	P.bOverride_AutoExposureSpeedUp = true;
	P.AutoExposureSpeedUp = AutoExposureSpeed;
	P.bOverride_AutoExposureSpeedDown = true;
	P.AutoExposureSpeedDown = AutoExposureSpeed;
	Capture->PostProcessBlendWeight = 1.0f;
	Capture->ShowFlags.SetMotionBlur(false);
	Capture->ShowFlags.SetTemporalAA(false);
}

void AAzosVisionCamera::Configure(const AzosScene::FVisionCamera& Camera)
{
	if (!Camera.bValid)
	{
		return;
	}
	const int32 W = FMath::Clamp(Camera.Width, 1, MaxPixels);
	const int32 H = FMath::Clamp(Camera.Height, 1, MaxPixels);
	const bool bSize = Target == nullptr || Target->SizeX != W || Target->SizeY != H;
	Def = Camera;
	Def.Width = W;
	Def.Height = H;
	Def.Fps = FMath::Clamp(Camera.Fps, 1, MaxFps);
	Capture->FOVAngle = static_cast<float>(FMath::RadiansToDegrees(2.0 * FMath::Atan(0.5 * W / Def.FocalPx)));
	if (bSize)
	{
		Target = NewObject<UTextureRenderTarget2D>(this);
		Target->RenderTargetFormat = ETextureRenderTargetFormat::RTF_RGBA8_SRGB;
		Target->ClearColor = FLinearColor::Black;
		Target->bAutoGenerateMips = false;
		Target->InitAutoFormat(W, H);
		Target->UpdateResourceImmediate(true);
		Capture->TextureTarget = Target;
		Pictures = 0;
		UE_LOG(LogAzosIG, Display, TEXT("Vision camera: %d x %d px, %.1f deg wide, %d Hz, %.2f m ahead, %.2f m right, %.2f m below the reference point, %.1f deg pitch"),
			W, H, Capture->FOVAngle, Def.Fps, Def.XM, Def.YM, Def.ZM, Def.PitchDeg);
	}
}

void AAzosVisionCamera::Follow(const FTransform& Ownship, double Now, const TArray<AActor*>& Hidden)
{
	if (Target == nullptr)
	{
		return;
	}
	const FVector Location = Ownship.TransformPosition(FVector(Def.XM, Def.YM, -Def.ZM) * CmPerM);
	const FQuat Rotation = Ownship.GetRotation() * FRotator(Def.PitchDeg, 0.0, 0.0).Quaternion();
	SetActorLocationAndRotation(Location, Rotation);
	UpdateCesiumCamera(Location, Rotation.Rotator());
	if (Now < NextPicture)
	{
		return;
	}
	NextPicture = FMath::Max(NextPicture + 1.0 / Def.Fps, Now); // the camera's rate, not the IG's
	Capture->HiddenActors.Reset();
	for (AActor* A : Hidden)
	{
		if (A != nullptr)
		{
			Capture->HiddenActors.Add(A);
		}
	}
	Capture->CaptureScene();
	PicturePose = FTransform(Rotation, Location);
	++Pictures;
}

void AAzosVisionCamera::UpdateCesiumCamera(const FVector& Location, const FRotator& Rotation)
{
	ACesiumCameraManager* Manager = ACesiumCameraManager::GetDefaultCameraManager(this);
	if (Manager == nullptr)
	{
		return;
	}
	const FCesiumCamera Camera(FVector2D(Def.Width, Def.Height), Location, Rotation, Capture->FOVAngle);
	if (CesiumCamera >= 0)
	{
		Manager->UpdateCamera(CesiumCamera, Camera);
	}
	else
	{
		CesiumCamera = Manager->AddCamera(Camera);
	}
}

void AAzosVisionCamera::Stop()
{
	if (CesiumCamera >= 0)
	{
		const UWorld* World = GetWorld();
		if (World != nullptr && !World->bIsTearingDown)
		{
			if (ACesiumCameraManager* Manager = ACesiumCameraManager::GetDefaultCameraManager(this))
			{
				Manager->RemoveCamera(CesiumCamera);
			}
		}
		CesiumCamera = -1;
	}
	Pictures = 0; // a picture from before is not shown again
	NextPicture = 0.0;
}

void AAzosVisionCamera::EndPlay(const EEndPlayReason::Type Reason)
{
	Stop();
	Super::EndPlay(Reason);
}

bool AAzosVisionCamera::Draw(UCanvas* Canvas, const FBox2D& Rect, float Dim, FAzosVisionView& OutView) const
{
	if (Canvas == nullptr || Target == nullptr || Target->GetResource() == nullptr || Pictures <= 0)
	{
		return false;
	}
	const FVector2D Size = Rect.GetSize();
	const float Shade = FMath::Clamp(1.0f - Dim, 0.0f, 1.0f);
	FCanvasTileItem Picture(Rect.Min, Target->GetResource(), Size, FLinearColor(Shade, Shade, Shade, 1.0f));
	Picture.BlendMode = SE_BLEND_Opaque;
	Canvas->DrawItem(Picture);
	OutView.Camera = PicturePose;
	OutView.Origin = Rect.Min;
	OutView.Size = Size;
	OutView.FocalPx = Def.FocalPx * Size.X / FMath::Max(1, Def.Width);
	return true;
}

void AAzosVisionCamera::SetLayer(FName Name, FLayer Layer)
{
	if (Layer)
	{
		Overlays.Add(Name, MoveTemp(Layer));
	}
	else
	{
		Overlays.Remove(Name);
	}
}

void AAzosVisionCamera::DrawLayers(UCanvas* Canvas, const FAzosVisionView& View) const
{
	for (const TPair<FName, FLayer>& L : Overlays)
	{
		L.Value(Canvas, View);
	}
}
