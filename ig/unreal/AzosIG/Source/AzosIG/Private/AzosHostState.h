// What the host (simulator) last told the image generator, decoded from CIGI (docs/icd/cigi-ig.md).
#pragma once

#include "AzosIG.h"
#include "CigiCodec.h"
#include "CoreMinimal.h"

struct FAzosHostState
{
	// Frame
	uint32 HostFrame = 0;
	uint32 Timestamp = 0;
	double FrameTime = 0.0; // FPlatformTime::Seconds() when the last host message arrived

	// Ownship (Entity Control and Rate Control), extrapolated from EntityTime
	bool bHaveEntity = false;
	double EntityTime = 0.0;
	AzosCigi::FEntity Entity {};
	AzosCigi::FRate Rate {};

	// Articulated parts (index = part ID) and the rotor hub rates
	bool bHavePart[AzosIG::PartCount] = {};
	AzosCigi::FArtPart Part[AzosIG::PartCount] = {};
	double PartTime = 0.0;
	float MainRotorRateDegS = 0.0f;
	float TailRotorRateDegS = 0.0f;

	// Entity components
	bool bLight[AzosIG::CompSearchlight + 1] = {}; // indexed by component ID 1..4
	bool bEngineRunning[2] = {};
	float EngineN1[2] = {};
	bool bRotorTurning = false;
	float RotorNrPct = 0.0f;
	float RotorThrustN = 0.0f;
	float RotorPowerW = 0.0f;
	float RotorConingDeg = 0.0f;
	float RotorRatedW = 0.0f; // the engine rating the simulator scales power with (Data 6), 0 = not given

	// System components
	bool bHaveOrigin = false;
	double OriginLat = 52.0;
	double OriginLon = 5.0;
	double OriginElevM = 0.0;
	bool bGeoidKnown = false;
	double GeoidM = 0.0;
	AzosIG::ESimState SimState = AzosIG::ESimState::Running;
	float SimSpeed = 1.0f;
	int32 HttpPort = 0; // the host's web server (cockpit display pages), 0 = not given

	// View mode component
	bool bHaveViewMode = false;
	AzosIG::EView View = AzosIG::EView::Chase;
	uint32 ViewModeSerial = 0; // counts changes of View and of the host's view serial (each command)
	uint32 HostViewSerial = 0; // the host's view serial (Data 6): a new one is a new command
	double TowerLat = 0.0;
	double TowerLon = 0.0;
	double TowerMslM = 0.0;

	// Environment
	bool bHaveCelestial = false;
	AzosCigi::FCelestial Celestial {};
	bool bHaveAtmos = false;
	AzosCigi::FAtmos Atmos {};
	bool bHaveCloud = false;
	AzosCigi::FWeather Cloud {};
	bool bHaveRain = false;
	AzosCigi::FWeather Rain {};
	uint32 EnvSerial = 0; // counts environment packets

	// View definition and control
	bool bHaveViewDef = false;
	AzosCigi::FViewDef ViewDef {};
	bool bHaveViewCtrl = false;
	AzosCigi::FViewCtrl ViewCtrl {}; // its angles are the cockpit view's resting look

	// Cockpit view: glance at the panel (View component Glance)
	bool bHaveGlance = false;
	uint32 GlanceCount = 0; // the host's glance presses: each one turns the view to the panel or back
	float GlanceYawDeg = 0.0f;   // the glance look: right of the nose
	float GlancePitchDeg = 0.0f; // above the nose
	float GlanceFovDeg = 0.0f;   // horizontal
	float GlanceTimeS = 0.0f;    // eased in and out over this time
	float GlanceHoldS = 0.0f;    // the P key held this long ends the glance on release

	// The controller's look in the chase and orbit views (View component Look)
	bool bLook = false;
	float LookX = 0.0f; // -1..1, right
	float LookY = 0.0f; // -1..1, up
	float LookRateDegS = 0.0f;

	// The controller's menu presses (System component Menu): counters, compared with the last seen
	bool bHaveMenuInput = false;
	uint32 MenuCount[AzosIG::MenuKeys] = {};

	// The aural alert (System components Aural and Aural Text)
	bool bHaveAural = false;
	AzosIG::EAural AuralKind = AzosIG::EAural::None;
	uint32 AuralSerial = 0;   // a new serial is a new alert to play
	uint32 AuralMessage = 0;  // CAS message number
	bool bAuralWarningOn = false; // a warning is still unacknowledged (the tone may go on)
	bool bAuralIgPlays = false;   // the host chose the IG to play the alerts
	FString AuralText;        // e.g. "ENG 1 FAIL"
};
