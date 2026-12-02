// The image generator's menu: Esc, or the controller's OPTIONS through the simulator, opens it over
// the picture and the simulator pauses while it is open (docs/icd/cigi-ig.md, IG state event).
// Mouse, keyboard (arrows, Enter, Esc) and controller (D-pad up/down/left/right, Cross [A] select,
// Circle [B] back: the simulator counts the presses, System component Menu) drive it. Drawn with
// the canvas, scaled with the window height (readable from 1080p to 1440p and above).
//
// The crash screen is a page of the same menu, so the controller, the keyboard and the mouse work it
// alike: it opens when the simulator reports a crash, shows CRASHED or COLLISION with the
// simulator's reason, and offers to fly again from here, from the start location, to change the
// location, or the menu. It stays until the simulator leaves the crash (a reset from anywhere).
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
	bool bCrashed = false;  // the simulator reports a crash: the crash screen
	bool bCollision = false; // something was hit (COLLISION), else CRASHED
	FString CrashReason;    // the simulator's reason in words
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
	FlyHere,           // crash screen: on the ground here (the nearest clear spot), rotor turning
	FlyStart,          // crash screen: on the ground at the start location
	ChangeLocation,    // crash screen: "ui open launcher" (its CHANGE LOCATION)
};

class FAzosMenu
{
public:
	bool IsOpen() const { return bOpen; }
	void Open();
	void Close();
	/** The crash screen (its own page; the menu is reached from it and comes back to it). */
	/** The crash screen; bFlyAgain: the simulator knows the two "fly again" requests (an older one does not: those rows are left out). */
	void OpenCrash(bool bFlyAgain);
	/** The simulator has left the crash: the crash screen closes; a menu opened from it stays. */
	void EndCrash();
	bool IsCrashPage() const { return bOpen && bCrashPage; }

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
	/** The rows of the crash screen. */
	enum ECrashItem : int32
	{
		CrashFlyHere,
		CrashFlyStart,
		CrashChangeLocation,
		CrashMenu,
		CrashItemCount
	};
	int32 GetCurrent() const { return bConfirmQuit ? ItemQuit : Current; }
	bool IsConfirmingQuit() const { return bConfirmQuit; }

private:
	EAzosMenuAction Change(FAzosMenuModel& M, int32 Step);
	FString RowText(int32 Item, const FAzosMenuModel& M, FString& Value) const;
	int32 CrashFirst() const { return bCrashFlyAgain ? static_cast<int32>(CrashFlyHere) : static_cast<int32>(CrashChangeLocation); }
	int32 RowCount() const { return bCrashPage ? static_cast<int32>(CrashItemCount) - CrashFirst() : static_cast<int32>(ItemCount); }
	void DrawCrash(UCanvas* Canvas, const FAzosMenuModel& M);

	bool bOpen = false;
	bool bCrashPage = false;  // the crash screen is the page shown
	bool bFromCrash = false;  // the menu was opened from the crash screen: it goes back to it
	bool bCrashFlyAgain = true; // the crash screen has its two "fly again" rows
	bool bConfirmQuit = false;
	int32 Current = ItemResume;
	int32 ConfirmChoice = 0; // 0 No, 1 Yes
	// rows of the last drawing, canvas pixels (mouse hit test)
	TArray<FBox2D> Rows;
	FVector2D LastMouse = FVector2D(-1.0, -1.0);
};
