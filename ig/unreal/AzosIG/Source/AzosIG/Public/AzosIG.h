// AZOS image generator: module, log category and the identifiers of docs/icd/cigi-ig.md.
#pragma once

#include "CoreMinimal.h"

DECLARE_LOG_CATEGORY_EXTERN(LogAzosIG, Log, All);

namespace AzosIG
{
	// Entities and views
	constexpr uint16 OwnshipId = 0;

	// Articulated parts of the ownship
	enum EPart : uint8
	{
		PartMrHub = 1,
		PartMrBlade1 = 2, // blades 1..4 are parts 2..5
		PartSwashplate = 6,
		PartServoFwd = 7, // forward, left, right, tail: 7..10
		PartTrHub = 11,
		PartTrBlades = 12,
		PartCyclic = 13,
		PartCollective = 14,
		PartPedals = 15,
		PartSkids = 16,
		PartSearchlight = 17,
		PartCount = 18,
	};
	constexpr int32 MainBlades = 4;
	constexpr int32 Servos = 4;

	// Component classes and identifiers
	constexpr uint8 ClassEntity = 0;
	constexpr uint8 ClassView = 1;
	constexpr uint8 ClassSystem = 13;
	enum EEntityComponent : uint16
	{
		CompNavLights = 1,
		CompStrobes = 2,
		CompLandingLight = 3,
		CompSearchlight = 4,
		CompEngine1 = 5,
		CompEngine2 = 6,
		CompRotor = 7,
	};
	constexpr uint16 CompSysOrigin = 1;
	constexpr uint16 CompSysState = 2;
	constexpr uint16 CompSysWeb = 3; // the host's web server: Component Data 1 = its HTTP port
	constexpr uint16 CompViewMode = 1;
	constexpr uint16 CompViewGlance = 2; // the cockpit view's glance at the panel: Data 1 = presses, 2-6 = the look
	constexpr uint16 CompViewLook = 3;   // the controller's look (R1 + right stick): Data 1 x, 2 y (-1..1), 3 rate deg/s
	constexpr uint16 CompSysAural = 4;   // the aural alert: state = kind, Data 1 serial, 2 message, 3 warning on, 4 IG plays
	constexpr uint16 CompSysMenu = 5;    // the controller's menu presses (counters, Data 1..5 and 6 low/high half)
	constexpr uint16 CompSysAuralText = 6; // the alert's text, 4 ASCII characters a word, first in the high byte
	constexpr uint16 CompSysCrashText = 7; // why the aircraft crashed (Instance ID = part of the text; AzosScene::FCrashText)

	// Aural alert kinds (System component Aural, state)
	enum class EAural : uint8
	{
		None,
		Warning,
		Caution
	};

	// Menu Input counters (System component Menu)
	enum EMenuKey : int32
	{
		MenuToggle,
		MenuUp,
		MenuDown,
		MenuSelect,
		MenuBack,
		MenuLeft,
		MenuRight,
		MenuKeys
	};

	// Event Notification from the IG: the IG state (docs/icd/cigi-ig.md)
	constexpr uint16 EventState = 1;
	constexpr uint32 StateMenuOpen = 1u;
	constexpr uint32 StateSoundOn = 2u;
	constexpr uint32 StateMenuAvailable = 4u;
	constexpr uint32 StateViewShift = 8u;
	constexpr uint32 StateSolid = 32u; // the IG reports contacts of the hull with its scenery and checks start spots
	constexpr uint32 StateNoScenery = 64u; // the scenery did not load where the aircraft is: flat ground at the simulator's height
	constexpr uint32 StateDestDrawn = 16u; // the destination marker is drawn
	constexpr uint32 StateObstShift = 16u; // bits 16-23: the obstacles drawn
	constexpr uint32 StateRouteOn = 8u;    // Show route is on
	constexpr uint32 StateVisionCamera = 128u; // the vision camera's picture is shown
	constexpr uint32 StateRouteShift = 24u; // bits 24-31: the route points drawn
	enum class ERequest : uint8
	{
		None,
		OpenTelemetry,
		OpenGroundStation,
		OpenMission,
		OpenLauncher,
		Acknowledge,
		Quit,
		FlyHere,  // the crash screen: on the ground where the aircraft is, rotor turning
		FlyStart, // the crash screen: on the ground at the start location
		// the pilot aids of the menu (docs/icd/cigi-ig.md "Pilot aids")
		EnginesUp,   // both engine switches one step up (OFF > IDLE > FLY)
		EnginesDown, // one step down (on the ground only)
		ApHover,
		ApAlt,
		ApHdg,
		ApSpd,
		AutoTakeoff,
		AutoLand,
		ApOff,
		Mission,     // the FMS engaged on the loaded route, or disengaged
		Help,        // the controls and help card shown or hidden
		AdviceOn,
		AdviceOff,
	};

	// Weather layers
	constexpr uint8 LayerCloud1 = 1;
	constexpr uint8 LayerRain = 4;

	// HOT
	constexpr uint16 HotOwnship = 0;

	enum class EView : uint8
	{
		Cockpit,
		Chase,
		Orbit,
		Tower,
		Free,
		Count
	};
	const TCHAR* ViewName(EView View);

	enum class ESimState : uint8
	{
		Running,
		Paused,
		Crashed
	};

	// Geometry of the model (docs/icd/cigi-ig.md), metres in body axes x forward, y right, z up.
	constexpr double RotorRadiusM = 5.1;
	constexpr double HubHeightM = 1.5;
	constexpr double SkidHeightM = -1.6;
	constexpr double TrGearRatio = 9.07; // = IG_TR_GEAR_RATIO (params/sim_ig.ini), kept equal by tools/check_rules.py
	constexpr double RotorNominalRadS = 41.5;
	constexpr double CmPerM = 100.0;

	// The status text (the HUD, small font): margin and line spacing; its bottom line sits this many
	// lines above the window's bottom, clear of the providers' credits (two lines)
	constexpr float HudMarginPx = 12.0f;
	constexpr float HudLineGap = 1.15f;
	constexpr float HudBottomLines = 4.5f;
}
