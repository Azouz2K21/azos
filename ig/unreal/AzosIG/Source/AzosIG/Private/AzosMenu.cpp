// The image generator's menu. See AzosMenu.h.
#include "AzosMenu.h"

#include "AzosScene.h"

#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"

namespace
{
	using namespace AzosIG;

	// Sizes at a 1080-pixel-high window; scaled with the height
	constexpr float BaseHeightPx = 1080.0f;
	constexpr float MinScale = 0.6f;
	constexpr float PanelWidthPx = 560.0f;
	constexpr float PaddingPx = 22.0f;
	constexpr float RowHeightPx = 38.0f;
	constexpr float TitlePx = 24.0f;
	constexpr float TextPx = 20.0f;
	constexpr float HintPx = 14.0f;
	constexpr float VolumeStep = 0.1f;
	const FLinearColor ColShade(0.0f, 0.0f, 0.0f, 0.35f);
	const FLinearColor ColPanel(0.03f, 0.04f, 0.05f, 0.88f);
	const FLinearColor ColHighlight(0.12f, 0.36f, 0.70f, 0.95f);
	const FLinearColor ColText(0.95f, 0.95f, 0.92f);
	const FLinearColor ColValue(0.72f, 0.86f, 1.0f);
	const FLinearColor ColDim(0.62f, 0.64f, 0.66f);
	// the crash screen
	constexpr float CrashPanelWidthPx = 640.0f;
	constexpr float CrashPanelGap = 0.06f; // the panel ends this far (of the picture's width) left of the middle:
	                                       // a view from behind keeps the aircraft in sight beside it
	constexpr float CrashTitlePx = 44.0f;
	constexpr float CrashReasonPx = 22.0f;
	constexpr int32 CrashReasonLineChars = 44; // the reason wraps at a space after about this many characters
	const FLinearColor ColCrashShade(0.08f, 0.0f, 0.0f, 0.36f);
	const FLinearColor ColCrashPanel(0.035f, 0.012f, 0.012f, 0.96f);
	const FLinearColor ColCrashTitle(1.0f, 0.30f, 0.22f);
	const FLinearColor ColCrashBar(0.85f, 0.12f, 0.08f, 1.0f);

	const TCHAR* ViewTitle(EView V)
	{
		switch (V)
		{
		case EView::Cockpit: return TEXT("Cockpit");
		case EView::Chase: return TEXT("Chase");
		case EView::Orbit: return TEXT("Orbit");
		case EView::Tower: return TEXT("Tower");
		case EView::Free: return TEXT("Free camera");
		default: return TEXT("-");
		}
	}

	void Tile(UCanvas* C, float X, float Y, float W, float H, const FLinearColor& Color)
	{
		FCanvasTileItem T(FVector2D(X, Y), FVector2D(W, H), Color);
		T.BlendMode = SE_BLEND_Translucent;
		C->DrawItem(T);
	}

	/** Text of a given pixel height; returns its width. RightX > 0 right-aligns it there. */
	float Label(UCanvas* C, UFont* Font, const FString& S, float X, float Y, float HeightPx, const FLinearColor& Color, float RightX = 0.0f)
	{
		const float Scale = HeightPx / FMath::Max(1.0f, static_cast<float>(Font->GetMaxCharHeight()));
		float W = 0.0f;
		float H = 0.0f;
		C->TextSize(Font, S, W, H, Scale, Scale);
		FCanvasTextItem Item(FVector2D(RightX > 0.0f ? RightX - W : X, Y), FText::FromString(S), Font, Color);
		Item.Scale = FVector2D(Scale, Scale);
		Item.EnableShadow(FLinearColor(0.0f, 0.0f, 0.0f, 0.6f));
		C->DrawItem(Item);
		return W;
	}
}

void FAzosMenu::Open()
{
	bOpen = true;
	bCrashPage = false;
	bFromCrash = false;
	bConfirmQuit = false;
	bApPage = false;
	Items.Reset();
	Relayout();
	Current = 0;
	LastMouse = FVector2D(-1.0, -1.0);
}

void FAzosMenu::Sync(const FAzosMenuModel& M)
{
	bAidsRows = M.bAids && !M.bCrashed;
	bGuideRows = bAidsRows && M.bGuide;
	if (bApPage && !bAidsRows)
	{
		bApPage = false; // the simulator has gone, or crashed: back to the menu
		Relayout();
		GoTo(ItemResume);
		return;
	}
	Relayout();
}

void FAzosMenu::Relayout()
{
	const int32 Was = Items.IsValidIndex(Current) ? Items[Current] : INDEX_NONE;
	Items.Reset();
	const int32 N = bApPage ? static_cast<int32>(ApItemCount) : static_cast<int32>(ItemCount);
	for (int32 I = 0; I < N; ++I)
	{
		const bool bAid = !bApPage && (I == ItemEngines || I == ItemAutopilot);
		const bool bGuide = !bApPage && (I == ItemHelp || I == ItemAdvice);
		if ((bAid && !bAidsRows) || (bGuide && !bGuideRows))
		{
			continue;
		}
		Items.Add(I);
	}
	const int32 At = Was == INDEX_NONE ? INDEX_NONE : Items.IndexOfByKey(Was);
	Current = At != INDEX_NONE ? At : FMath::Clamp(Current, 0, Items.Num() - 1);
}

void FAzosMenu::GoTo(int32 Item)
{
	const int32 At = Items.IndexOfByKey(Item);
	Current = At != INDEX_NONE ? At : 0;
}

void FAzosMenu::Close()
{
	bOpen = false;
	bCrashPage = false;
	bFromCrash = false;
	bConfirmQuit = false;
	bApPage = false;
}

void FAzosMenu::OpenCrash(bool bFlyAgain)
{
	bOpen = true;
	bCrashPage = true;
	bCrashFlyAgain = bFlyAgain;
	bFromCrash = false;
	bConfirmQuit = false;
	bApPage = false;
	Current = 0;
	LastMouse = FVector2D(-1.0, -1.0);
}

void FAzosMenu::EndCrash()
{
	if (bCrashPage)
	{
		Close();
	}
	bFromCrash = false;
}

void FAzosMenu::Up()
{
	if (bConfirmQuit)
	{
		ConfirmChoice = 0;
		return;
	}
	Current = (Current + RowCount() - 1) % RowCount();
}

void FAzosMenu::Down()
{
	if (bConfirmQuit)
	{
		ConfirmChoice = 1;
		return;
	}
	Current = (Current + 1) % RowCount();
}

EAzosMenuAction FAzosMenu::Change(FAzosMenuModel& M, int32 Step)
{
	if (bConfirmQuit)
	{
		ConfirmChoice = Step > 0 ? 1 : 0;
		return EAzosMenuAction::None;
	}
	if (bCrashPage || bApPage)
	{
		return EAzosMenuAction::None; // nothing to change on the crash screen and the Autopilot page
	}
	switch (GetCurrent())
	{
	case ItemEngines:
		return Step > 0 ? EAzosMenuAction::EnginesUp : EAzosMenuAction::EnginesDown;
	case ItemAdvice:
		return M.bAdvice ? EAzosMenuAction::AdviceOff : EAzosMenuAction::AdviceOn;
	case ItemView:
	{
		const int32 N = static_cast<int32>(EView::Count);
		M.View = static_cast<EView>((static_cast<int32>(M.View) + N + Step) % N);
		return EAzosMenuAction::ViewChanged;
	}
	case ItemSound:
		M.bSound = !M.bSound;
		return EAzosMenuAction::SoundChanged;
	case ItemVolume:
		M.Volume = FMath::Clamp(FMath::RoundToFloat((M.Volume + Step * VolumeStep) / VolumeStep) * VolumeStep, 0.0f, 1.0f);
		M.bSound = M.bSound || Step > 0;
		return EAzosMenuAction::SoundChanged;
	case ItemStatus:
		M.bStatusText = !M.bStatusText;
		return EAzosMenuAction::StatusChanged;
	case ItemRoute:
		M.bShowRoute = !M.bShowRoute;
		return EAzosMenuAction::RouteChanged;
	case ItemVisionCamera:
		M.bVisionCamera = !M.bVisionCamera;
		return EAzosMenuAction::VisionCameraChanged;
	default:
		return EAzosMenuAction::None;
	}
}

EAzosMenuAction FAzosMenu::Select(FAzosMenuModel& M)
{
	if (bConfirmQuit)
	{
		if (ConfirmChoice == 1)
		{
			return EAzosMenuAction::Quit;
		}
		bConfirmQuit = false;
		return EAzosMenuAction::None;
	}
	if (bCrashPage)
	{
		switch (Current + CrashFirst())
		{
		case CrashFlyHere:
			return EAzosMenuAction::FlyHere;
		case CrashFlyStart:
			return EAzosMenuAction::FlyStart;
		case CrashChangeLocation:
			return EAzosMenuAction::ChangeLocation;
		default:
			// the menu, from which Back (or Resume) comes back here
			bCrashPage = false;
			bFromCrash = true;
			Relayout();
			GoTo(ItemView);
			return EAzosMenuAction::None;
		}
	}
	if (bApPage)
	{
		return SelectAutopilot();
	}
	switch (GetCurrent())
	{
	case ItemResume:
		if (bFromCrash)
		{
			// nothing to resume after a crash: back to the crash screen
			bCrashPage = true;
			bFromCrash = false;
			Current = 0;
			return EAzosMenuAction::None;
		}
		Close();
		return EAzosMenuAction::Closed;
	case ItemEngines:
		return EAzosMenuAction::EnginesUp;
	case ItemAutopilot:
		bApPage = true;
		Relayout();
		Current = 0;
		return EAzosMenuAction::None;
	case ItemHelp:
		return EAzosMenuAction::Help;
	case ItemAdvice:
		return Change(M, +1);
	case ItemView:
	case ItemSound:
	case ItemStatus:
	case ItemRoute:
	case ItemVisionCamera:
		return Change(M, +1);
	case ItemVolume:
		// up in steps, then back to silent
		if (M.Volume >= 1.0f - KINDA_SMALL_NUMBER)
		{
			M.Volume = 0.0f;
			return EAzosMenuAction::SoundChanged;
		}
		return Change(M, +1);
	case ItemTelemetry:
		return EAzosMenuAction::OpenTelemetry;
	case ItemGroundStation:
		return EAzosMenuAction::OpenGroundStation;
	case ItemQuit:
		bConfirmQuit = true;
		ConfirmChoice = 0;
		return EAzosMenuAction::None;
	default:
		return EAzosMenuAction::None;
	}
}

EAzosMenuAction FAzosMenu::SelectAutopilot()
{
	switch (GetCurrent())
	{
	case ApItemHover:
		return EAzosMenuAction::ApHover;
	case ApItemAlt:
		return EAzosMenuAction::ApAlt;
	case ApItemHdg:
		return EAzosMenuAction::ApHdg;
	case ApItemSpd:
		return EAzosMenuAction::ApSpd;
	case ApItemAutoTo:
		return EAzosMenuAction::AutoTakeoff;
	case ApItemAutoLand:
		return EAzosMenuAction::AutoLand;
	case ApItemMission:
		return EAzosMenuAction::Mission;
	case ApItemOff:
		return EAzosMenuAction::ApOff;
	default:
		(void)Back();
		return EAzosMenuAction::None;
	}
}

EAzosMenuAction FAzosMenu::Back()
{
	if (bConfirmQuit)
	{
		bConfirmQuit = false;
		return EAzosMenuAction::None;
	}
	if (bApPage)
	{
		bApPage = false;
		Relayout();
		GoTo(ItemAutopilot);
		return EAzosMenuAction::None;
	}
	if (bCrashPage)
	{
		// Esc or OPTIONS on the crash screen: the menu
		bCrashPage = false;
		bFromCrash = true;
		Relayout();
		GoTo(ItemView);
		return EAzosMenuAction::None;
	}
	if (bFromCrash)
	{
		bCrashPage = true;
		bFromCrash = false;
		Current = 0;
		return EAzosMenuAction::None;
	}
	Close();
	return EAzosMenuAction::Closed;
}

EAzosMenuAction FAzosMenu::Mouse(const FVector2D& At, bool bClick, FAzosMenuModel& M)
{
	const bool bMoved = At != LastMouse;
	LastMouse = At;
	int32 Hit = INDEX_NONE;
	for (int32 I = 0; I < Rows.Num(); ++I)
	{
		if (Rows[I].IsInside(At))
		{
			Hit = I;
			break;
		}
	}
	if (Hit == INDEX_NONE || (!bConfirmQuit && Hit >= RowCount()))
	{
		return EAzosMenuAction::None; // (the rows drawn last may be those of the other page)
	}
	if (bMoved || bClick)
	{
		if (bConfirmQuit)
		{
			ConfirmChoice = Hit;
		}
		else
		{
			Current = Hit;
		}
	}
	return bClick ? Select(M) : EAzosMenuAction::None;
}

FString FAzosMenu::RowText(int32 Item, const FAzosMenuModel& M, FString& Out) const
{
	Out.Reset();
	switch (Item)
	{
	case ItemResume:
		return TEXT("Resume");
	case ItemView:
		Out = FString::Printf(TEXT("<  %s  >"), ViewTitle(M.View));
		return TEXT("View");
	case ItemTelemetry:
		return TEXT("Open telemetry window");
	case ItemGroundStation:
		return TEXT("Open ground station");
	case ItemSound:
		Out = M.bSound ? TEXT("On") : TEXT("Off");
		return TEXT("Sound");
	case ItemVolume:
		Out = FString::Printf(TEXT("<  %d %%  >"), FMath::RoundToInt(M.Volume * 100.0f));
		return TEXT("Volume");
	case ItemStatus:
		Out = M.bStatusText ? TEXT("Shown") : TEXT("Hidden");
		return TEXT("Status text (H)");
	case ItemRoute:
		Out = M.bShowRoute ? TEXT("On") : TEXT("Off");
		return TEXT("Show route");
	case ItemVisionCamera:
		Out = M.bVisionCamera ? TEXT("Shown") : TEXT("Hidden");
		return TEXT("Vision camera (I, R3)");
	case ItemQuit:
		return TEXT("Quit the image generator");
	case ItemEngines:
		Out = FString::Printf(TEXT("<  %s  >"), *M.Engines);
		return TEXT("Engines");
	case ItemAutopilot:
		if (!M.bModesValid)
		{
			Out = TEXT("---  >");
		}
		else
		{
			FString Modes;
			for (int32 B = 0; B < AzosScene::ApModes; ++B)
			{
				if ((M.ApModes & (1u << B)) != 0u)
				{
					Modes += (Modes.IsEmpty() ? TEXT("") : TEXT(" ")) + FString(ANSI_TO_TCHAR(AzosScene::ApModeName(1u << B)));
				}
			}
			Out = (Modes.IsEmpty() ? FString(TEXT("off")) : Modes) + TEXT("  >");
		}
		return TEXT("Autopilot");
	case ItemHelp:
		Out = M.bHelp ? TEXT("Shown") : TEXT("Hidden");
		return TEXT("Controls and help (F1)");
	case ItemAdvice:
		Out = M.bAdvice ? TEXT("On") : TEXT("Off");
		return TEXT("Advice of the alerts");
	default:
		return FString();
	}
}

FString FAzosMenu::ApRowText(int32 Item, const FAzosMenuModel& M, FString& Out) const
{
	static const TCHAR* const Names[ApItemCount] = { TEXT("HOVER"), TEXT("ALT  altitude hold"), TEXT("HDG  heading hold"),
		TEXT("SPD  speed hold"), TEXT("AUTO T/O  take-off"), TEXT("AUTO LAND  landing"), TEXT("Mission  the loaded route (FMS)"),
		TEXT("All off"), TEXT("Back") };
	static const uint32 Bits[ApItemCount] = { AzosScene::ApHover, AzosScene::ApAlt, AzosScene::ApHdg, AzosScene::ApSpd,
		AzosScene::ApAutoTo, AzosScene::ApAutoLand, AzosScene::ApFms, 0u, 0u };
	Out.Reset();
	if (Item < 0 || Item >= ApItemCount)
	{
		return FString();
	}
	if (Bits[Item] != 0u && M.bModesValid && (M.ApModes & Bits[Item]) != 0u)
	{
		Out = TEXT("ON");
	}
	return Names[Item];
}

void FAzosMenu::DrawCrash(UCanvas* C, const FAzosMenuModel& M)
{
	UFont* Font = GEngine != nullptr ? GEngine->GetMediumFont() : nullptr;
	if (Font == nullptr)
	{
		return;
	}
	// the reason in lines of about CrashReasonLineChars characters, broken at spaces
	TArray<FString> Lines;
	{
		FString Rest = M.CrashReason.IsEmpty() ? FString(TEXT("The simulator gave no reason.")) : M.CrashReason;
		while (Rest.Len() > CrashReasonLineChars)
		{
			int32 At = Rest.Left(CrashReasonLineChars + 1).Find(TEXT(" "), ESearchCase::CaseSensitive, ESearchDir::FromEnd);
			At = At <= 0 ? CrashReasonLineChars : At;
			Lines.Add(Rest.Left(At).TrimEnd());
			Rest = Rest.Mid(At).TrimStart();
		}
		Lines.Add(Rest);
	}
	static const TCHAR* const RowNames[CrashItemCount] = { TEXT("Fly again from here"), TEXT("Fly again from the start location"),
		TEXT("Change location"), TEXT("Menu") };
	static const TCHAR* const RowHints[CrashItemCount] = { TEXT("on the ground at this place, rotor turning"),
		TEXT("on the ground where this flight started"), TEXT("opens the AZOS launcher"), TEXT("view, sound, quit") };
	const float S = FMath::Max(MinScale, C->ClipY / BaseHeightPx);
	const float Pad = PaddingPx * S;
	const float RowH = RowHeightPx * S * 1.15f;
	const float W = CrashPanelWidthPx * S;
	const float HeaderH = CrashTitlePx * S * 1.3f + Lines.Num() * CrashReasonPx * S * 1.3f + Pad * 1.4f;
	const float FooterH = HintPx * S * 2.6f + Pad;
	const float H = Pad + HeaderH + RowCount() * RowH + FooterH;
	const float X0 = FMath::Max(Pad, C->ClipX * (0.5f - CrashPanelGap) - W);
	const float Y0 = (C->ClipY - H) * 0.5f;
	Tile(C, 0.0f, 0.0f, C->ClipX, C->ClipY, ColCrashShade);
	Tile(C, X0, Y0, W, H, ColCrashPanel);
	Tile(C, X0, Y0, W, 5.0f * S, ColCrashBar);
	float Y = Y0 + Pad;
	Label(C, Font, M.bCollision ? TEXT("COLLISION") : TEXT("CRASHED"), X0 + Pad, Y, CrashTitlePx * S, ColCrashTitle);
	Y += CrashTitlePx * S * 1.3f;
	for (const FString& Line : Lines)
	{
		Label(C, Font, Line, X0 + Pad, Y, CrashReasonPx * S, ColText);
		Y += CrashReasonPx * S * 1.3f;
	}
	Y += Pad * 0.8f;
	Rows.Reset();
	for (int32 I = 0; I < RowCount(); ++I)
	{
		const int32 Item = I + CrashFirst();
		const FBox2D Row(FVector2D(X0 + Pad * 0.5f, Y), FVector2D(X0 + W - Pad * 0.5f, Y + RowH));
		Rows.Add(Row);
		if (I == Current)
		{
			Tile(C, Row.Min.X, Row.Min.Y, Row.Max.X - Row.Min.X, RowH, ColHighlight);
		}
		const float TextY = Y + (RowH - TextPx * S) * 0.5f;
		Label(C, Font, RowNames[Item], X0 + Pad, TextY, TextPx * S, ColText);
		Label(C, Font, RowHints[Item], 0.0f, TextY + (TextPx - HintPx) * S * 0.6f, HintPx * S, I == Current ? ColText : ColDim, X0 + W - Pad);
		Y += RowH;
	}
	Y += Pad * 0.6f;
	Label(C, Font, TEXT("Arrows or D-pad: choose    Enter or Cross (A): select    Mouse: point and click"), X0 + Pad, Y, HintPx * S, ColDim);
	Y += HintPx * S * 1.3f;
	Label(C, Font, TEXT("Esc or OPTIONS: menu    The ground station's RESET buttons work too"), X0 + Pad, Y, HintPx * S, ColDim);
}

void FAzosMenu::Draw(UCanvas* C, const FAzosMenuModel& M)
{
	UFont* Font = GEngine != nullptr ? GEngine->GetMediumFont() : nullptr;
	if (!bOpen || C == nullptr || Font == nullptr)
	{
		return;
	}
	if (bCrashPage && !bConfirmQuit)
	{
		DrawCrash(C, M);
		return;
	}
	const float S = FMath::Max(MinScale, C->ClipY / BaseHeightPx);
	const float Pad = PaddingPx * S;
	const float RowH = RowHeightPx * S;
	const float W = PanelWidthPx * S;
	const int32 N = bConfirmQuit ? 2 : RowCount();
	const float HeaderH = (TitlePx + HintPx) * S + Pad * 1.6f;
	const float FooterH = HintPx * S * 2.6f + Pad;
	const float H = Pad + HeaderH + N * RowH + FooterH;
	const float X0 = (C->ClipX - W) * 0.5f;
	const float Y0 = (C->ClipY - H) * 0.5f;

	Tile(C, 0.0f, 0.0f, C->ClipX, C->ClipY, ColShade);
	Tile(C, X0, Y0, W, H, ColPanel);
	float Y = Y0 + Pad;
	Label(C, Font, bConfirmQuit ? TEXT("Quit the image generator?") : (bApPage ? TEXT("Autopilot") : TEXT("AZOS image generator")), X0 + Pad, Y,
		TitlePx * S, ColText);
	Y += TitlePx * S * 1.25f;
	const TCHAR* Sub = bFromCrash ? TEXT("The flight has ended: Resume or Esc goes back to the crash screen")
		: (M.bHostLive ? TEXT("Simulation paused") : TEXT("No simulator connected"));
	if (!bConfirmQuit && bApPage)
	{
		Sub = TEXT("Each mode turns on or off as its panel button does; the flight resumes");
	}
	else if (!bConfirmQuit && GetCurrent() == ItemEngines)
	{
		Sub = TEXT("Right or Enter: both switches a step up (OFF, IDLE, FLY)   Left: down, on the ground");
	}
	Label(C, Font, Sub, X0 + Pad, Y, HintPx * S, ColDim);
	Y += HintPx * S + Pad * 1.6f - Pad * 0.6f;

	Rows.Reset();
	for (int32 I = 0; I < N; ++I)
	{
		const bool bCurrent = bConfirmQuit ? (I == ConfirmChoice) : (I == Current);
		const FBox2D Row(FVector2D(X0 + Pad * 0.5f, Y), FVector2D(X0 + W - Pad * 0.5f, Y + RowH));
		Rows.Add(Row);
		if (bCurrent)
		{
			Tile(C, Row.Min.X, Row.Min.Y, Row.Max.X - Row.Min.X, RowH, ColHighlight);
		}
		const float TextY = Y + (RowH - TextPx * S) * 0.5f;
		if (bConfirmQuit)
		{
			Label(C, Font, I == 0 ? TEXT("No, back to the menu") : TEXT("Yes, quit"), X0 + Pad, TextY, TextPx * S, ColText);
		}
		else
		{
			FString V;
			const FString Name = bApPage ? ApRowText(Items[I], M, V) : RowText(Items[I], M, V);
			Label(C, Font, Name, X0 + Pad, TextY, TextPx * S, ColText);
			if (!V.IsEmpty())
			{
				Label(C, Font, V, 0.0f, TextY, TextPx * S, ColValue, X0 + W - Pad);
			}
		}
		Y += RowH;
	}
	Y += Pad * 0.6f;
	Label(C, Font, TEXT("Arrows or D-pad: choose and change    Enter or Cross (A): select"), X0 + Pad, Y, HintPx * S, ColDim);
	Y += HintPx * S * 1.3f;
	Label(C, Font, TEXT("Esc, Circle (B) or OPTIONS: back    Mouse: point and click"), X0 + Pad, Y, HintPx * S, ColDim);
}
