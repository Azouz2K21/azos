// Game mode of the image generator: the camera pawn, the status HUD and one AAzosIGDirector.
// Works on any map (the packaged build starts on /Engine/Maps/Entry): everything is spawned here.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"
#include "GameFramework/HUD.h"

#include "AzosIGGameMode.generated.h"

class AAzosIGDirector;

UCLASS()
class AAzosIGGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	AAzosIGGameMode();
	virtual void StartPlay() override;
	AAzosIGDirector* GetDirector() const { return Director; }

private:
	UPROPERTY()
	AAzosIGDirector* Director = nullptr;
};

/** Status text (link, ownship, world, weather, keys; hidden until H) and the menu over the picture. */
UCLASS()
class AAzosHUD : public AHUD
{
	GENERATED_BODY()

public:
	virtual void DrawHUD() override;
};
