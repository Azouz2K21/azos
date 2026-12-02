// The image generator's menu. See AzosMenu.h.
#include "AzosMenu.h"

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
	constexpr float PanelWidthPx = 500.0f;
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
	bConfirmQuit = false;
	Current = ItemResume;
	LastMouse = FVector2D(-1.0, -1.0);
}

void FAzosMenu::Close()
{
	bOpen = false;
	bConfirmQuit = false;
}

void FAzosMenu::Up()
{
	if (bConfirmQuit)
	{
		ConfirmChoice = 0;
		return;
	}
	Current = (Current + ItemCount - 1) % ItemCount;
}

void FAzosMenu::Down()
{
	if (bConfirmQuit)
	{
		ConfirmChoice = 1;
		return;
	}
	Current = (Current + 1) % ItemCount;
}

EAzosMenuAction FAzosMenu::Change(FAzosMenuModel& M, int32 Step)
{
	if (bConfirmQuit)
	{
		ConfirmChoice = Step > 0 ? 1 : 0;
		return EAzosMenuAction::None;
	}
	switch (Current)
	{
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
	switch (Current)
	{
	case ItemResume:
		Close();
		return EAzosMenuAction::Closed;
	case ItemView:
	case ItemSound:
	case ItemStatus:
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

EAzosMenuAction FAzosMenu::Back()
{
	if (bConfirmQuit)
	{
		bConfirmQuit = false;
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
	if (Hit == INDEX_NONE)
	{
		return EAzosMenuAction::None;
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
	case ItemQuit:
		return TEXT("Quit the image generator");
	default:
		return FString();
	}
}

void FAzosMenu::Draw(UCanvas* C, const FAzosMenuModel& M)
{
	UFont* Font = GEngine != nullptr ? GEngine->GetMediumFont() : nullptr;
	if (!bOpen || C == nullptr || Font == nullptr)
	{
		return;
	}
	const float S = FMath::Max(MinScale, C->ClipY / BaseHeightPx);
	const float Pad = PaddingPx * S;
	const float RowH = RowHeightPx * S;
	const float W = PanelWidthPx * S;
	const int32 N = bConfirmQuit ? 2 : static_cast<int32>(ItemCount);
	const float HeaderH = (TitlePx + HintPx) * S + Pad * 1.6f;
	const float FooterH = HintPx * S * 2.6f + Pad;
	const float H = Pad + HeaderH + N * RowH + FooterH;
	const float X0 = (C->ClipX - W) * 0.5f;
	const float Y0 = (C->ClipY - H) * 0.5f;

	Tile(C, 0.0f, 0.0f, C->ClipX, C->ClipY, ColShade);
	Tile(C, X0, Y0, W, H, ColPanel);
	float Y = Y0 + Pad;
	Label(C, Font, bConfirmQuit ? TEXT("Quit the image generator?") : TEXT("AZOS image generator"), X0 + Pad, Y, TitlePx * S, ColText);
	Y += TitlePx * S * 1.25f;
	Label(C, Font, M.bHostLive ? TEXT("Simulation paused") : TEXT("No simulator connected"), X0 + Pad, Y, HintPx * S, ColDim);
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
			const FString Name = RowText(I, M, V);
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
