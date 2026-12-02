// Game mode and HUD. See AzosIGGameMode.h.
#include "AzosIGGameMode.h"

#include "AzosCameraPawn.h"
#include "AzosIG.h"
#include "AzosIGDirector.h"
#include "CanvasItem.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/Font.h"
#include "Engine/World.h"
#include "EngineUtils.h"
#include "GameFramework/PlayerController.h"

namespace
{
	constexpr float HudMarginPx = 12.0f;
	constexpr float HudLineGap = 1.15f;
	const FLinearColor HudText(0.95f, 0.95f, 0.9f);
	const FLinearColor HudShadow(0.0f, 0.0f, 0.0f, 0.8f);
	const FLinearColor HudWarning(1.0f, 0.75f, 0.1f);
	constexpr float HudBottomLines = 4.5f;   // clear of the providers' credits (two lines) at the bottom
}

AAzosIGGameMode::AAzosIGGameMode()
{
	DefaultPawnClass = AAzosCameraPawn::StaticClass();
	HUDClass = AAzosHUD::StaticClass();
	PlayerControllerClass = APlayerController::StaticClass();
}

void AAzosIGGameMode::StartPlay()
{
	for (TActorIterator<AAzosIGDirector> It(GetWorld()); It; ++It)
	{
		Director = *It; // placed in a level by hand
		break;
	}
	if (Director == nullptr)
	{
		FActorSpawnParameters Params;
		Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
		Director = GetWorld()->SpawnActor<AAzosIGDirector>(Params);
	}
	if (Director == nullptr)
	{
		UE_LOG(LogAzosIG, Error, TEXT("Game mode: cannot spawn the IG director"));
	}
	Super::StartPlay();
	if (APlayerController* PC = GetWorld()->GetFirstPlayerController())
	{
		// mouse look without clicking; the cursor stays hidden in the window
		PC->SetInputMode(FInputModeGameOnly());
		PC->bShowMouseCursor = false;
	}
}

void AAzosHUD::DrawHUD()
{
	Super::DrawHUD();
	const AAzosIGGameMode* Mode = GetWorld() != nullptr ? GetWorld()->GetAuthGameMode<AAzosIGGameMode>() : nullptr;
	if (Mode == nullptr || Mode->GetDirector() == nullptr || Canvas == nullptr)
	{
		return;
	}
	Mode->GetDirector()->DrawOverlay(Canvas); // under the status text and the menu
	TArray<FString> Lines;
	Mode->GetDirector()->GetStatusLines(Lines);
	UFont* Font = GEngine != nullptr ? GEngine->GetSmallFont() : nullptr;
	if (Font == nullptr)
	{
		return;
	}
	const float LineHeight = Font->GetMaxCharHeight() * HudLineGap;
	float Y = HudMarginPx;
	for (const FString& Line : Lines)
	{
		FCanvasTextItem Item(FVector2D(HudMarginPx, Y), FText::FromString(Line), Font, HudText);
		Item.EnableShadow(HudShadow);
		Canvas->DrawItem(Item);
		Y += LineHeight;
	}
	// The Google tile totals and caps, always shown (also with H), above the providers' credits at
	// the bottom (the Cesium world: nothing but Cesium's own credit line)
	const FString Budget = Mode->GetDirector()->GetWorldLine();
	if (!Budget.IsEmpty())
	{
		const bool bWarn = Mode->GetDirector()->IsTileBudgetWarning();
		FCanvasTextItem Item(FVector2D(HudMarginPx, Canvas->ClipY - HudBottomLines * LineHeight), FText::FromString(Budget), Font,
			bWarn ? HudWarning : HudText);
		Item.EnableShadow(HudShadow);
		Canvas->DrawItem(Item);
	}
	Mode->GetDirector()->DrawMenu(Canvas);
}
