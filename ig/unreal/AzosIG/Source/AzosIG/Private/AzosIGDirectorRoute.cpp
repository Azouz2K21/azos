// The FMS route in the picture and the vision camera's inset (docs/icd/cigi-ig.md "Route" and
// "Vision camera"); the drawing itself is in AzosRoute.h and AzosVisionCamera.h.
#include "AzosIGDirector.h"

#include "AzosHelicopter.h"
#include "AzosIG.h"
#include "AzosObstacles.h"
#include "AzosRoute.h"
#include "AzosVisionCamera.h"
#include "CanvasItem.h"
#include "CesiumGeoreference.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "HAL/PlatformTime.h"

namespace
{
	using namespace AzosIG;

	constexpr double HostSilentS = 1.0;
	constexpr double RouteTimeoutS = 2.0;        // the route header (10 Hz) missing this long: no route
	constexpr double RouteBuildEveryS = 0.1;     // the lines are made again for the camera at most this often,
	constexpr double RouteEyeMoveM = 2.0;        // when the camera moved this far or zoomed, or the route changed
	constexpr float RouteZoomChange = 0.02f;
	constexpr double RouteGroundEveryS = 0.25;   // one point's terrain traced this often, round and round (finer tiles)
	constexpr double VisionReportTimeoutS = 1.0; // no report component this long: NO REPORT and no boxes

	// the inset, sizes at a 1080-pixel-high window
	constexpr float InsetHeightFrac = 0.25f;     // of the window's height: 270 px at 1080, the camera's own size
	constexpr float InsetMaxWidthFrac = 0.34f;   // of the window's width (narrow windows)
	constexpr float InsetMarginPx = 16.0f;
	constexpr float InsetTitlePx = 15.0f;
	constexpr float InsetLabelPx = 13.0f;
	constexpr float InsetBorderPx = 1.5f;
	constexpr float BoxLinePx = 2.0f;
	constexpr float CamerasOffDim = 0.65f;       // the cameras are off: the last picture, dimmed
	constexpr float BaseHeightPx = 1080.0f;
	constexpr float MinScale = 0.6f;
	constexpr int32 DefaultWidth = 480;          // before the simulator defines the camera
	constexpr int32 DefaultHeight = 270;
	const FLinearColor InsetBack(0.02f, 0.03f, 0.04f, 0.86f);
	const FLinearColor InsetBorder(0.55f, 0.62f, 0.68f, 1.0f);
	const FLinearColor InsetTitle(0.93f, 0.95f, 0.96f);
	const FLinearColor InsetDim(0.62f, 0.67f, 0.71f);
	const FLinearColor InsetAmber(1.0f, 0.71f, 0.15f);
	const FLinearColor BoxValid(0.23f, 0.84f, 0.96f);   // cyan: a box of a valid report
	const FLinearColor BoxNotValid(1.0f, 0.71f, 0.15f); // amber: the report says it is not valid

	float TextScale(UFont* Font, float HeightPx)
	{
		return HeightPx / FMath::Max(1.0f, static_cast<float>(Font->GetMaxCharHeight()));
	}

	float TextWidthPx(UCanvas* C, UFont* Font, const FString& S, float HeightPx)
	{
		const float Scale = TextScale(Font, HeightPx);
		float W = 0.0f;
		float H = 0.0f;
		C->TextSize(Font, S, W, H, Scale, Scale);
		return W;
	}

	/** Text of a pixel height at X, Y (its top left, or its top right with bRight). */
	void DrawText(UCanvas* C, UFont* Font, const FString& S, float X, float Y, float HeightPx, const FLinearColor& Color, bool bRight = false)
	{
		const float Scale = TextScale(Font, HeightPx);
		const float W = bRight ? TextWidthPx(C, Font, S, HeightPx) : 0.0f;
		FCanvasTextItem Item(FVector2D(X - W, Y), FText::FromString(S), Font, Color);
		Item.Scale = FVector2D(Scale, Scale);
		Item.EnableShadow(FLinearColor(0.0f, 0.0f, 0.0f, 0.7f));
		C->DrawItem(Item);
	}

	void Frame(UCanvas* C, const FBox2D& R, const FLinearColor& Color, float Thickness)
	{
		FCanvasBoxItem Box(R.Min, R.GetSize());
		Box.SetColor(Color);
		Box.LineThickness = Thickness;
		C->DrawItem(Box);
	}

	void Fill(UCanvas* C, const FBox2D& R, const FLinearColor& Color)
	{
		FCanvasTileItem Tile(R.Min, R.GetSize(), Color);
		Tile.BlendMode = SE_BLEND_Translucent;
		C->DrawItem(Tile);
	}
}

// ---- the route ------------------------------------------------------------------------------------

void AAzosIGDirector::SetShowRoute(bool bOn, const TCHAR* Why)
{
	if (bOn != bShowRoute)
	{
		UE_LOG(LogAzosIG, Display, TEXT("Show route: %s (%s)"), bOn ? TEXT("on") : TEXT("off"), Why);
	}
	bShowRoute = bOn;
}

void AAzosIGDirector::UpdateRoute(double Now)
{
	UWorld* World = GetWorld();
	const AzosScene::FRoute& R = Host.Route;
	const bool bLive = bShowRoute && Host.bHaveRoute && Now - Host.RouteTime < RouteTimeoutS && R.bOn && R.Count >= 2 &&
		Georeference != nullptr && World != nullptr;
	if (!bLive)
	{
		if (IsValid(Route) && (Route->HasRoute() || !Route->IsHidden()))
		{
			Route->Clear();
			Route->SetActorHiddenInGame(true);
		}
		RouteDrawn = 0;
		return;
	}
	if (!IsValid(Route))
	{
		FActorSpawnParameters P;
		P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
		Route = World->SpawnActor<AAzosRoute>(AAzosRoute::StaticClass(), FTransform::Identity, P);
		if (Route == nullptr)
		{
			return;
		}
	}
	// a new set of points is drawn once all of it has come; the last complete one stays meanwhile
	if (R.Serial != Route->GetSerial() || !Route->HasRoute())
	{
		bool bComplete = true;
		for (int32 K = 0; K < R.Count && bComplete; ++K)
		{
			const AzosScene::FRoutePoint& Q = Host.RoutePoints[K];
			bComplete = Q.bValid && Q.Serial == R.Serial && Q.Index == K;
		}
		if (bComplete)
		{
			TArray<AAzosRoute::FPoint> Points;
			Points.SetNum(R.Count);
			for (int32 K = 0; K < R.Count; ++K)
			{
				const AzosScene::FRoutePoint& Q = Host.RoutePoints[K];
				double Lon = R.RefLonDeg + Q.DLonDeg;
				Lon -= Lon > 180.0 ? 360.0 : (Lon < -180.0 ? -360.0 : 0.0);
				Points[K].LonLatH = FVector(Lon, R.RefLatDeg + Q.DLatDeg, Q.AltMslM + Geoid());
				Points[K].TurnRadiusM = Q.TurnRadiusM;
				Points[K].Type = Q.Type;
				Points[K].PlanFlags = Q.PlanFlags;
				Points[K].Waypoint = Q.Waypoint;
			}
			Route->SetRoute(Georeference, Points, R.Serial);
			RouteGroundNext = 0;
			bRouteDirty = true;
			UE_LOG(LogAzosIG, Display, TEXT("Route: %d points (set %u)"), R.Count, R.Serial);
		}
	}
	if (!Route->HasRoute())
	{
		RouteDrawn = 0;
		return;
	}
	const bool bReplan = (R.Flags & AzosScene::RouteReplan) != 0u || R.PathState == AzosScene::EPathState::Planning;
	const FVector Aircraft = Ownship != nullptr ? Ownship->GetActorLocation() : FVector::ZeroVector;
	bRouteDirty |= Route->SetState(R.Active, bReplan, Ownship != nullptr && Host.bHaveEntity ? &Aircraft : nullptr);
	// the lines down from the route's waypoints: the IG's terrain under them, traced again and again
	if (Now >= RouteNextGround)
	{
		RouteNextGround = Now + RouteGroundEveryS;
		const int32 K = RouteGroundNext++ % Route->NumPoints();
		double Lat = 0.0;
		double Lon = 0.0;
		double GroundEll = 0.0;
		if (Route->GroundWanted(K, Lat, Lon) && TraceGround(Lat, Lon, GroundEll))
		{
			bRouteDirty |= Route->SetGround(K, GroundEll);
		}
	}
	// the lines keep their width on the screen: made again as the camera moves or zooms
	FVector2D ViewSize(1920.0, 1080.0);
	if (UGameViewportClient* Viewport = World->GetGameViewport())
	{
		Viewport->GetViewportSize(ViewSize);
	}
	const bool bMoved = FVector::Dist(LastCameraLocation, RouteBuiltEye) > RouteEyeMoveM * CmPerM ||
		FMath::Abs(LastCameraFov - RouteBuiltFov) > RouteZoomChange * FMath::Max(RouteBuiltFov, 1.0f);
	if ((bRouteDirty || bMoved) && Now >= RouteNextBuild)
	{
		Route->UpdateForCamera(Georeference, LastCameraLocation, LastCameraFov, ViewSize.X);
		RouteBuiltEye = LastCameraLocation;
		RouteBuiltFov = LastCameraFov;
		RouteNextBuild = Now + RouteBuildEveryS;
		bRouteDirty = false;
	}
	if (Route->IsHidden())
	{
		Route->SetActorHiddenInGame(false);
	}
	RouteDrawn = Route->NumPoints();
}

// ---- the vision camera ----------------------------------------------------------------------------

void AAzosIGDirector::SetVisionCamera(bool bOn, const TCHAR* Why)
{
	if (bOn != bVisionCamera)
	{
		UE_LOG(LogAzosIG, Display, TEXT("Vision camera picture: %s (%s)"), bOn ? TEXT("shown") : TEXT("hidden"), Why);
	}
	bVisionCamera = bOn;
}

bool AAzosIGDirector::VisionInsetShown() const
{
	return bVisionCamera && !Menu.IsOpen() && !bCrashed && !bCover && !(Host.bHaveAids && Host.Aids.bHelp);
}

void AAzosIGDirector::UpdateVisionCamera(double Now)
{
	// the simulator's presses (the controller's R3, "ig camera"): each one shows or hides the picture;
	// a silent or new simulator's count starts afresh (it is not a press)
	const FString HostText = Link.GetHostText();
	if (!Link.HasHost() || Now - Link.GetLastMessageTime() > HostSilentS || HostText != VisionHost)
	{
		VisionHost = HostText;
		Host.bHaveVisionPresses = false;
		SeenVisionPresses = -1;
	}
	if (Host.bHaveVisionPresses)
	{
		if (SeenVisionPresses >= 0 && static_cast<int64>(Host.VisionPresses) != SeenVisionPresses)
		{
			SetVisionCamera(!bVisionCamera, TEXT("simulator"));
		}
		SeenVisionPresses = static_cast<int64>(Host.VisionPresses);
	}
	UWorld* World = GetWorld();
	if (!VisionInsetShown() || Ownship == nullptr || !Host.bHaveVisionCamera || World == nullptr)
	{
		if (IsValid(VisionCamera))
		{
			VisionCamera->Stop(); // no pictures, and no tiles loaded for them
		}
		return;
	}
	if (!IsValid(VisionCamera))
	{
		FActorSpawnParameters P;
		P.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
		VisionCamera = World->SpawnActor<AAzosVisionCamera>(AAzosVisionCamera::StaticClass(), FTransform::Identity, P);
		if (VisionCamera == nullptr)
		{
			return;
		}
		// the layers over the picture: the obstacles the vision computer reports (another sensor's
		// returns, a lidar's, would be one more: VisionCamera->SetLayer(TEXT("lidar"), ...))
		VisionCamera->SetLayer(TEXT("sensed"), [this](UCanvas* C, const FAzosVisionView& V) { DrawSensedBoxes(C, V); });
	}
	VisionCamera->Configure(Host.VisionCamera);
	// what the camera sees: the scenery and the obstacles, not the aircraft it is on or the aids drawn
	// for the pilot
	const TArray<AActor*> Hidden = { Ownship, Route, DestMarker };
	VisionCamera->Follow(Ownship->GetActorTransform(), Now, Hidden);
}

void AAzosIGDirector::DrawVisionInset(UCanvas* Canvas, UFont* Font, float S, double Now, const FBox2D* NoteRect)
{
	if (!VisionInsetShown() || Canvas == nullptr || Font == nullptr)
	{
		return;
	}
	const bool bCam = Host.bHaveVisionCamera;
	const AzosScene::FVisionCamera& Cam = Host.VisionCamera;
	const float Aspect = bCam ? static_cast<float>(Cam.Width) / FMath::Max(1, Cam.Height) : static_cast<float>(DefaultWidth) / DefaultHeight;
	float H = InsetHeightFrac * Canvas->ClipY;
	float W = H * Aspect;
	if (W > InsetMaxWidthFrac * Canvas->ClipX)
	{
		W = InsetMaxWidthFrac * Canvas->ClipX;
		H = W / Aspect;
	}
	const float Margin = InsetMarginPx * S;
	const float TitlePx = InsetTitlePx * S;
	const float TitleH = TitlePx * 1.6f;
	// at the bottom right, above the status text's bottom line and the providers' credits; above
	// the IG's note when that is long enough to reach it
	UFont* Small = GEngine != nullptr ? GEngine->GetSmallFont() : nullptr;
	const float HudLine = Small != nullptr ? Small->GetMaxCharHeight() * HudLineGap : 14.0f;
	float Bottom = Canvas->ClipY - (HudBottomLines + 1.0f) * HudLine;
	const float X = Canvas->ClipX - Margin - W;
	if (NoteRect != nullptr && FBox2D(FVector2D(X, Bottom - H - TitleH), FVector2D(X + W, Bottom)).Intersect(*NoteRect))
	{
		Bottom = NoteRect->Min.Y - Margin;
	}
	const FBox2D Whole(FVector2D(X, Bottom - H - TitleH), FVector2D(X + W, Bottom));
	const FBox2D Picture(FVector2D(X, Bottom - H), FVector2D(X + W, Bottom));
	Fill(Canvas, Whole, InsetBack);

	// what the picture can say: the camera, the vision computer, its newest report
	const AzosScene::FVisionReport& Rep = Host.VisionReport;
	const bool bReportLive = Host.bHaveVisionReport && Now - Host.VisionReportTime < VisionReportTimeoutS;
	const FString NotValid = ANSI_TO_TCHAR(AzosScene::VisionStatusText(Rep.Status));
	FString State;
	FLinearColor StateColor = InsetAmber;
	float Dim = 0.0f;
	if (!bCam)
	{
		State = TEXT("NO VISION CAMERA");
	}
	else if (!Cam.bOn)
	{
		State = TEXT("CAMERAS OFF");
		Dim = CamerasOffDim;
	}
	else if (bReportLive && !Rep.bUnitOn)
	{
		State = TEXT("VISION COMPUTER OFF");
	}
	else if (!bReportLive || !Rep.bReport)
	{
		State = TEXT("NO REPORT");
	}
	else if (!NotValid.IsEmpty())
	{
		State = TEXT("NOT VALID: ") + NotValid;
	}
	else
	{
		State = FString::Printf(TEXT("%d obstacle%s"), Rep.Count, Rep.Count == 1 ? TEXT("") : TEXT("s"));
		StateColor = InsetTitle;
	}
	const float TextY = Whole.Min.Y + (TitleH - TitlePx) * 0.5f;
	const float Pad = TitlePx * 0.5f;
	DrawText(Canvas, Font, State, Whole.Max.X - Pad, TextY, TitlePx, StateColor, true);
	const float Room = W - 3.0f * Pad - TextWidthPx(Canvas, Font, State, TitlePx);
	const FString Title = TEXT("VISION CAMERA");
	const FString Detail = bCam ? FString::Printf(TEXT("%s  %d x %d  %d Hz"), *Title, Cam.Width, Cam.Height, Cam.Fps) : Title;
	const FString& Shown = TextWidthPx(Canvas, Font, Detail, TitlePx) <= Room ? Detail : Title;
	if (TextWidthPx(Canvas, Font, Shown, TitlePx) <= Room)
	{
		DrawText(Canvas, Font, Shown, Whole.Min.X + Pad, TextY, TitlePx, InsetDim);
	}

	FAzosVisionView Seen;
	if (bCam && IsValid(VisionCamera) && VisionCamera->Draw(Canvas, Picture, Dim, Seen))
	{
		if (Cam.bOn)
		{
			VisionCamera->DrawLayers(Canvas, Seen);
		}
	}
	else
	{
		const FString Wait = bCam ? TEXT("no picture yet") : TEXT("the simulator sends no camera");
		const float LabelPx = InsetLabelPx * S;
		DrawText(Canvas, Font, Wait, Picture.Min.X + Pad, Picture.GetCenter().Y - LabelPx * 0.5f, LabelPx, InsetDim);
	}
	Frame(Canvas, Picture, InsetBorder, FMath::Max(1.0f, InsetBorderPx * S));
}

void AAzosIGDirector::DrawSensedBoxes(UCanvas* Canvas, const FAzosVisionView& Vis) const
{
	const double Now = FPlatformTime::Seconds();
	UFont* Font = GEngine != nullptr ? GEngine->GetMediumFont() : nullptr;
	if (Georeference == nullptr || Font == nullptr || !Host.bHaveVisionReport || Now - Host.VisionReportTime >= VisionReportTimeoutS ||
		!Host.VisionReport.bUnitOn || !Host.VisionReport.bReport)
	{
		return;
	}
	const float S = FMath::Max(MinScale, Canvas->ClipY / BaseHeightPx);
	const bool bValid = AzosScene::VisionStatusText(Host.VisionReport.Status)[0] == '\0';
	const FLinearColor Color = bValid ? BoxValid : BoxNotValid;
	const FBox2D Inset(Vis.Origin, Vis.Origin + Vis.Size);
	const float LabelPx = InsetLabelPx * S;
	for (const FAzosHostState::FSensedSlot& O : Host.Sensed)
	{
		if (!O.bActive || !O.bHaveBox || !O.Box.bValid)
		{
			continue;
		}
		// the box: its footprint at the bottom (the entity), its length along the entity's heading
		const FVector Base = Georeference->TransformLongitudeLatitudeHeightPositionToUnreal(FVector(O.Entity.Lon, O.Entity.Lat, O.Entity.Alt + Geoid()));
		const FMatrix Esu = Georeference->ComputeEastSouthUpToUnrealTransformation(Base);
		const FVector East = Esu.TransformVector(FVector(1, 0, 0)).GetSafeNormal();
		const FVector North = -Esu.TransformVector(FVector(0, 1, 0)).GetSafeNormal();
		const FVector Up = Esu.TransformVector(FVector(0, 0, 1)).GetSafeNormal();
		const double Yaw = FMath::DegreesToRadians(static_cast<double>(O.Entity.Yaw));
		const FVector Along = (North * FMath::Cos(Yaw) + East * FMath::Sin(Yaw)) * O.Box.HalfLengthM * CmPerM;
		const FVector Across = (East * FMath::Cos(Yaw) - North * FMath::Sin(Yaw)) * O.Box.HalfWidthM * CmPerM;
		const FVector Top = Up * O.Box.HeightM * CmPerM;
		FBox2D Box(ForceInit);
		int32 InFront = 0;
		for (int32 I = 0; I < 8; ++I)
		{
			const FVector Corner = Base + Along * ((I & 1) ? 1.0 : -1.0) + Across * ((I & 2) ? 1.0 : -1.0) + ((I & 4) ? Top : FVector::ZeroVector);
			FVector2D P;
			if (Vis.Project(Corner, P))
			{
				Box += P;
				++InFront;
			}
		}
		if (InFront < 8)
		{
			continue; // partly behind the camera: not in its picture
		}
		const FBox2D Clipped(FVector2D(FMath::Max(Box.Min.X, Inset.Min.X), FMath::Max(Box.Min.Y, Inset.Min.Y)),
			FVector2D(FMath::Min(Box.Max.X, Inset.Max.X), FMath::Min(Box.Max.Y, Inset.Max.Y)));
		if (Clipped.Min.X >= Clipped.Max.X || Clipped.Min.Y >= Clipped.Max.Y)
		{
			continue;
		}
		Frame(Canvas, Clipped, Color, FMath::Max(1.0f, (O.Box.bNew ? 1.5f : 1.0f) * BoxLinePx * S));
		// its number and range; "top?" when the top was not seen (the box may be taller)
		const double RangeM = FVector::Dist(Vis.Camera.GetLocation(), Base + Top * 0.5) / CmPerM;
		const FString Label = FString::Printf(TEXT("%u  %.0f m%s"), O.Box.Id, RangeM, O.Box.bOpen ? TEXT("  top?") : TEXT(""));
		const float LabelW = TextWidthPx(Canvas, Font, Label, LabelPx);
		const float Lx = FMath::Clamp(Clipped.Min.X, Inset.Min.X + 2.0f, FMath::Max(Inset.Min.X + 2.0f, Inset.Max.X - LabelW - 2.0f));
		const float Ly = Clipped.Min.Y - LabelPx * 1.2f >= Inset.Min.Y ? Clipped.Min.Y - LabelPx * 1.2f : Clipped.Min.Y + 2.0f;
		DrawText(Canvas, Font, Label, Lx, Ly, LabelPx, Color);
	}
}
