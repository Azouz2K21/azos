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
//
// The pilot aids (docs/icd/cigi-ig.md "Pilot aids"), shown when the simulator takes them: Engines
// (right or select: both switches one step up, left: one step down), the Autopilot page (each mode
// toggles, the mission, all off; a choice resumes the flight with it), Controls and help, Advice.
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
	bool bShowRoute = true;     // the FMS's route drawn in the scene
	bool bVisionCamera = false; // the vision camera's picture (inset)
	bool bHostLive = false; // a simulator is connected: it is paused while the menu is open
	bool bCrashed = false;  // the simulator reports a crash: the crash screen
	bool bCollision = false; // something was hit (COLLISION), else CRASHED
	FString CrashReason;    // the simulator's reason in words
	// the pilot aids (Pilot aids component): left out with a simulator that does not take them
	bool bAids = false;
	bool bGuide = false;      // the pilot guidance: Controls and help, Advice
	bool bAdvice = true;      // the advice of the alerts is on
	bool bHelp = false;       // the help card is shown
	bool bModesValid = false; // ApModes is the flight computers'
	uint32 ApModes = 0;       // engaged autopilot modes (AzosScene::Ap*)
	FString Engines;          // both engines in words: "IDLE  FLY", or the switches when the states are not known
};

/** What a menu step asks the director to do. */
enum class EAzosMenuAction : uint8
{
	None,
	Closed,            // the menu closed (Resume, Esc, Circle/B)
	ViewChanged,
	SoundChanged,      // sound on/off or volume
	StatusChanged,
	RouteChanged,      // Show route on/off
	VisionCameraChanged, // the vision camera's picture shown or hidden
	OpenTelemetry,     // "ui open telemetry" through the simulator
	OpenGroundStation, // "ui open groundstation"
	Quit,              // confirmed
	FlyHere,           // crash screen: on the ground here (the nearest clear spot), rotor turning
	FlyStart,          // crash screen: on the ground at the start location
	ChangeLocation,    // crash screen: "ui open launcher" (its CHANGE LOCATION)
	// the pilot aids: each is a request to the simulator
	EnginesUp,
	EnginesDown,
	ApHover,           // the Autopilot page: these close the menu (the flight resumes with the mode)
	ApAlt,
	ApHdg,
	ApSpd,
	AutoTakeoff,
	AutoLand,
	ApOff,
	Mission,
	Help,              // closes the menu: the help card over the picture
	AdviceOn,
	AdviceOff,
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

	/** The rows of the model (the pilot aids come and go with the simulator): before the presses of a frame. */
	void Sync(const FAzosMenuModel& M);
	bool IsAutopilotPage() const { return bOpen && bApPage; }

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
		ItemEngines,
		ItemAutopilot,
		ItemHelp,
		ItemAdvice,
		ItemTelemetry,
		ItemGroundStation,
		ItemSound,
		ItemVolume,
		ItemStatus,
		ItemRoute,
		ItemVisionCamera,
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
	/** The rows of the Autopilot page. */
	enum EApItem : int32
	{
		ApItemHover,
		ApItemAlt,
		ApItemHdg,
		ApItemSpd,
		ApItemAutoTo,
		ApItemAutoLand,
		ApItemMission,
		ApItemOff,
		ApItemBack,
		ApItemCount
	};
	/** The item of the current row (EItem, or EApItem on the Autopilot page). */
	int32 GetCurrent() const { return bConfirmQuit ? static_cast<int32>(ItemQuit) : (Items.IsValidIndex(Current) ? Items[Current] : 0); }
	bool IsConfirmingQuit() const { return bConfirmQuit; }

private:
	EAzosMenuAction Change(FAzosMenuModel& M, int32 Step);
	EAzosMenuAction SelectAutopilot();
	FString RowText(int32 Item, const FAzosMenuModel& M, FString& Value) const;
	FString ApRowText(int32 Item, const FAzosMenuModel& M, FString& Value) const;
	int32 CrashFirst() const { return bCrashFlyAgain ? static_cast<int32>(CrashFlyHere) : static_cast<int32>(CrashChangeLocation); }
	int32 RowCount() const { return bCrashPage ? static_cast<int32>(CrashItemCount) - CrashFirst() : Items.Num(); }
	/** The rows of the page shown; the current row stays on its item where it can. */
	void Relayout();
	void GoTo(int32 Item);
	void DrawCrash(UCanvas* Canvas, const FAzosMenuModel& M);

	bool bOpen = false;
	bool bCrashPage = false;  // the crash screen is the page shown
	bool bFromCrash = false;  // the menu was opened from the crash screen: it goes back to it
	bool bCrashFlyAgain = true; // the crash screen has its two "fly again" rows
	bool bConfirmQuit = false;
	bool bApPage = false;     // the Autopilot page is shown
	bool bAidsRows = false;   // the simulator takes the pilot aids (Engines, Autopilot)
	bool bGuideRows = false;  // and has the pilot guidance (Controls and help, Advice)
	int32 Current = 0;        // row of the page shown
	TArray<int32> Items;      // the items of its rows (main menu or Autopilot page)
	int32 ConfirmChoice = 0; // 0 No, 1 Yes
	// rows of the last drawing, canvas pixels (mouse hit test)
	TArray<FBox2D> Rows;
	FVector2D LastMouse = FVector2D(-1.0, -1.0);
};
