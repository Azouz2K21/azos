// The image generator's menu: Esc, or the controller's OPTIONS through the simulator, opens it over
// the picture and the simulator pauses while it is open (docs/icd/cigi-ig.md, IG state event).
// Mouse, keyboard (arrows, Enter, Esc) and controller (D-pad up/down/left/right, Cross [A] select,
// Circle [B] back: the simulator counts the presses, System component Menu) drive it. Drawn with
// the canvas, scaled with the window height (readable from 1080p to 1440p and above).
#pragma once

#include "AzosIG.h"
#include "CoreMinimal.h"

class UCanvas;

/** What the menu shows and changes; the director owns it and applies the changes. */
struct FAzosMenuModel
{
	AzosIG::EView View = AzosIG::EView::Chase;
	bool bSound = true;
	float Volume = 0.8f; // 0..1
	bool bStatusText = false;
	bool bHostLive = false; // a simulator is connected: it is paused while the menu is open
};

/** What a menu step asks the director to do. */
enum class EAzosMenuAction : uint8
{
	None,
	Closed,            // the menu closed (Resume, Esc, Circle/B)
	ViewChanged,
	SoundChanged,      // sound on/off or volume
	StatusChanged,
	OpenTelemetry,     // "ui open telemetry" through the simulator
	OpenGroundStation, // "ui open groundstation"
	Quit,              // confirmed
};

class FAzosMenu
{
public:
	bool IsOpen() const { return bOpen; }
	void Open();
	void Close();

	void Up();
	void Down();
	EAzosMenuAction Left(FAzosMenuModel& M) { return Change(M, -1); }
	EAzosMenuAction Right(FAzosMenuModel& M) { return Change(M, +1); }
	EAzosMenuAction Select(FAzosMenuModel& M);
	/** Back (Esc, Circle/B): leaves the quit question, else closes the menu. */
	EAzosMenuAction Back();
	/** The mouse at a canvas position: the row under it becomes current; a click selects it. */
	EAzosMenuAction Mouse(const FVector2D& At, bool bClick, FAzosMenuModel& M);

	void Draw(UCanvas* Canvas, const FAzosMenuModel& M);

	/** The rows, for tests and the log. */
	enum EItem : int32
	{
		ItemResume,
		ItemView,
		ItemTelemetry,
		ItemGroundStation,
		ItemSound,
		ItemVolume,
		ItemStatus,
		ItemQuit,
		ItemCount
	};
	int32 GetCurrent() const { return bConfirmQuit ? ItemQuit : Current; }
	bool IsConfirmingQuit() const { return bConfirmQuit; }

private:
	EAzosMenuAction Change(FAzosMenuModel& M, int32 Step);
	FString RowText(int32 Item, const FAzosMenuModel& M, FString& Value) const;

	bool bOpen = false;
	bool bConfirmQuit = false;
	int32 Current = ItemResume;
	int32 ConfirmChoice = 0; // 0 No, 1 Yes
	// rows of the last drawing, canvas pixels (mouse hit test)
	TArray<FBox2D> Rows;
	FVector2D LastMouse = FVector2D(-1.0, -1.0);
};
