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
}
