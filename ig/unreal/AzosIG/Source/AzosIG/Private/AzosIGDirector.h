// The image generator's main loop: receives the host's CIGI frames, places the world (Cesium
// georeference, Google Photorealistic 3D Tiles or a flat ground), the ownship, the environment and
// the camera, answers Start of Frame and HAT/HOT, and fits the datum (docs/icd/cigi-ig.md).
//
// The world ("igWorld" in groundstation/local_config.json, or -AzosWorld=): "cesium" streams
// Cesium World Terrain, Bing Maps Aerial imagery (Sentinel-2 when Bing is refused) and Cesium OSM
// Buildings from Cesium ion with the user's free token ("cesiumIonToken"), "google" the Google
// Photorealistic 3D Tiles ("googleMapTilesKey", billed per tile), "flat" a flat ground. Default:
// "cesium" with a token, else "flat". The token and the key are read at run time (environment
// variables AZOS_CESIUM_ION_TOKEN / AZOS_GOOGLE_MAP_TILES_KEY, -AzosConfig=<file> or
// groundstation/local_config.json), set on the actors spawned here, never saved in the project
// and never logged or shown. Google requests are counted per UTC day and month
// in a file shared with the other clients and capped (FAzosTileBudget, "googleTilesMonthlyCap",
// "googleTilesDailyCap"): at a cap the IG falls back to the flat ground. The Google world loads with
// a low-tile profile (no preloading, a coarser screen-space error, a maximum load distance; keys
// Google* in Config/DefaultGame.ini), and -AzosFrozenView loads tiles only for requested pictures.
//
// Ground: the HAT/HOT answers are line traces against the terrain drawn (Cesium World Terrain with
// physics meshes; the OSM buildings and the ownship are left out), so that the simulator, which
// takes its ground contact from them, touches the ground that is seen (docs/icd/cigi-ig.md). The
// cameras keep clear of the terrain and of the buildings; the ownship is never drawn into the ground.
//
// Solid scenery (AzosIGDirectorSolid.cpp, docs/icd/cigi-ig.md "Solid scenery"): the hull segments the
// simulator defines are traced against the buildings and the terrain every frame and a contact is
// reported to it (it ends the flight); extra Cesium cameras at the ownship keep the scenery round it
// loaded and solid whatever the view looks at. After every start the picture is covered ("Loading
// scenery") until the tiles there are loaded and the spot is checked: clear of buildings within the
// rotor disc and its margin, no roof overhead, even ground; a blocked spot is answered with the
// nearest clear one. Where no terrain is loaded a flat ground is drawn at the simulator's height. A
// crash is shown: an impact sound, a jolt, and the crash screen (a page of the menu).
//
// The menu (Esc, the controller's OPTIONS) pauses the simulation; the IG state goes to the host in
// every IG message (Event Notification). -AzosMonitor=<n> (or Monitor=<n>) puts the window
// borderless full screen on monitor n: 1 the primary, then the others from left to right.
#pragma once

#include "AzosCigiLink.h"
#include "AzosCockpitDisplays.h"
#include "AzosHostState.h"
#include "AzosMenu.h"
#include "AzosTileBudget.h"
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "AzosIGDirector.generated.h"

class ACesiumGeoreference;
class ACesium3DTileset;
class UCesiumGlobeAnchorComponent;
class UStaticMeshComponent;
class AAzosEnvironment;
class AAzosRoute;
class AAzosVisionCamera;
struct FAzosVisionView;
class AAzosHelicopter;
class AAzosCameraPawn;
struct FCesiumSampleHeightResult;
struct FCesium3DTilesetLoadFailureDetails;
struct FCesiumRasterOverlayLoadFailureDetails;
class UCesiumIonRasterOverlay;
class UAzosTileExcluder;
class UAzosAuralPlayer;
class UAudioComponent;
class UCanvas;
class APlayerController;

UCLASS()
class AAzosIGDirector : public AActor
{
	GENERATED_BODY()

public:
	AAzosIGDirector();
	virtual void Tick(float DeltaSeconds) override;

	/** Status lines for the HUD (empty when hidden with H). */
	void GetStatusLines(TArray<FString>& Out) const;
	/** The world's line near the providers' attribution: the Cesium ion sources, or the Google 3D
	 *  Tiles totals and caps (empty on the flat ground). */
	FString GetWorldLine() const;
	/** True when that line is a warning (cap reached). */
	bool IsTileBudgetWarning() const { return bGoogleCapped; }
	/** The menu over the picture (when open). */
	void DrawMenu(UCanvas* Canvas);
	/** Under the status text and the menu: the "Loading scenery" cover, the crash flash, short notes. */
	void DrawOverlay(UCanvas* Canvas);

protected:
	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type Reason) override;

private:
	struct FHotSlot
	{
		double Lat = 0.0;
		double Lon = 0.0;
		double Alt = 0.0;
		uint8 Type = 1;
		bool bInFlight = false;
		bool bReady = false;
		bool bValid = false;
		double HeightEllipsoidM = 0.0;
		uint32 HostFrame = 0;      // of the request answered (its answer names it)
		uint32 AsyncHostFrame = 0; // of the request the tiles are sampled for
		bool bTracedSince = false; // a trace answered after that sampling started: its answer is old
		uint16 LsnSince = 0;       // host frame LSNs asked since: the answer's own reused means it is too old to name
	};

	void LoadSettings();
	TArray<FString> ConfigFiles() const;
	/** A secret (key, token): the environment variable, else <Field> in the first config file that
	 *  has it. Only [A-Za-z0-9] and AllowedChars, MinChars..MaxChars. Source names where it came from. */
	bool ReadSecret(const TCHAR* EnvironmentVariable, const TCHAR* Field, int32 MinChars, int32 MaxChars, const TCHAR* AllowedChars,
		const TCHAR* What, FString& Out, FString& Source) const;
	bool ReadGoogleKey(FString& Key);
	/** A string field of the first config file that has it, else empty. */
	FString ReadConfigString(const TCHAR* Field) const;
	/** A cap: -<Option><n>, then the environment variable, then <Field> in local_config.json, else Default. */
	int32 ReadCap(const TCHAR* Field, const TCHAR* Option, const TCHAR* EnvironmentVariable, int32 Default, FString& Source) const;
	/** Why Google is off (monthly/daily cap reached or disabled), for the screen and the log. */
	FString DescribeLimit() const;
	enum class EWorldKind : uint8
	{
		Flat,
		Cesium,
		Google
	};
	void SetupWorld(EWorldKind Kind, const FString& Secret);
	void CreateTileset(const FString& Key);
	/** Cesium World Terrain + imagery + OSM Buildings from Cesium ion. */
	void CreateCesiumWorld(const FString& Token);
	/** Remove the streamed world (cap reached or load failure) and show the flat ground. */
	void DropWorld();
	void EnableFlatGround();
	/** Stop the Google tiles (cap reached) and show the flat ground instead. */
	void StopGoogleTiles();
	/** Cap enforcement every frame; Google comes back on a new UTC day or month. */
	void UpdateTileBudget(double Now);
	void ApplyOrigin();
	void UpdateDatum(double Now);
	void ServiceHot(const TArray<FAzosHotAsk>& Requests);
	/** Height of the drawn terrain (no buildings) above the ellipsoid at a point: a line trace. */
	bool TraceGround(double Lat, double Lon, double& OutEllipsoidM) const;
	/** A camera position kept clear of the terrain and the buildings: the line from Pivot to Want
	 *  (if Pivot is given) and a least height above the ground under it. */
	FVector GuardCamera(const FVector* Pivot, const FVector& Want, const FVector& Up) const;
	/** The camera kept out of the obstacles: the line from the pivot (the aircraft) stops where it
	 *  would enter one; without a pivot, a camera inside one goes over its top. */
	FVector KeepOutOfObstacles(const FVector* Pivot, const FVector& Want) const;
	/** The ownship drawn on the ground, never into it (residual height errors while the simulator's
	 *  ground follows the IG's). */
	void GuardOwnship();
	/** Menu: the controller's presses (through the host), the keyboard and the mouse. */
	void HandleMenu(APlayerController* PC);
	void ApplyMenuAction(EAzosMenuAction Action, const FAzosMenuModel& Model);
	FAzosMenuModel MenuModel() const;
	void SetMenuOpen(bool bOpen);
	void SetSound(bool bOn, float NewVolume);
	/** A request to the host (open a window, acknowledge, quit), sent with the IG state. */
	void Request(AzosIG::ERequest What);
	AzosCigi::FEvent IgState() const;
	void UpdateAural(double Now);
	/** -AzosMonitor: borderless full screen on that monitor, a few frames after start. */
	void UpdateMonitor();
	void CollectHotResponses(TArray<AzosCigi::FHotResp>& Out);
	void OnHotSampled(ACesium3DTileset* Tiles, const TArray<FCesiumSampleHeightResult>& Results, const TArray<FString>& Warnings, uint16 HotId);
	void OnDatumSampled(ACesium3DTileset* Tiles, const TArray<FCesiumSampleHeightResult>& Results, const TArray<FString>& Warnings);
	void OnTilesetLoadFailure(const FCesium3DTilesetLoadFailureDetails& Details);
	void OnImageryLoadFailure(const FCesiumRasterOverlayLoadFailureDetails& Details);
	/** Load failures are handled here, outside Cesium's callbacks. */
	void UpdateWorldFailures();
	void HandleInput(float Dt);
	void SetGlance(bool bOn, const TCHAR* Why);
	void UpdateCamera(float Dt);
	/** Verification: -AzosShotDir=<dir> [-AzosShotEvery=<s>] saves a picture of each view in turn;
	 *  -AzosShotEvery=0 saves one when <dir>/request.txt appears (its text names the picture),
	 *  once the tiles in view have loaded. */
	void UpdateScreenshots(double Now);
	/** Load progress of the streamed world, % (the least loaded tileset; 100 on the flat ground). */
	float TilesLoadedPct() const;

	/** How a tileset loads: the Google world's low-tile profile, or Cesium's defaults. */
	struct FTileLoading
	{
		double ScreenSpaceError = 16.0;
		bool bPreload = true;          // ancestors and siblings ahead of need (more requests)
		double MaxLoadKm = 0.0;        // tiles wholly beyond it are left out (0: no limit)
		int32 SimultaneousLoads = 20;
	};
	void ApplyTileLoading(ACesium3DTileset* T, const FTileLoading& L);
	/** Frozen view (-AzosFrozenView): the tilesets load nothing, except while a requested picture waits. */
	/** The live cockpit displays on the helicopter's screens (after it is spawned). */
	void CreateDisplays();
	/** The overlay page once the window's size is known; then its picture every frame. */
	void UpdateGuidePage(double Now, bool bHostUp, int32 Port);
	void DrawGuidePage(UCanvas* Canvas);
	void SetTilesFrozen(bool bFrozen);
	/** Height of mean sea level above the ellipsoid at the origin, m. */
	double Geoid() const;

	// ---- solid scenery, start check, crash (AzosIGDirectorSolid.cpp) -------------------------------
	/** A simulator's frames are arriving. */
	bool HostLive(double Now) const;
	/** The IG can report contacts and check start spots: a Cesium world with its physics meshes. */
	bool IsSolid() const;
	/** Cesium cameras at the ownship, so that the tiles round it are loaded and solid in every view. */
	void UpdateCollisionCameras();
	void RemoveCollisionCameras();
	/** Trace the hull segments against the scenery; a contact seen in two frames is reported. */
	void UpdateContacts(double Now);
	/** One segment (world positions): the material touched (AzosScene::Material*, 0: nothing) and
	 *  the distance from A, m. */
	uint32 SegmentHit(const FVector& A, const FVector& B, uint32 Mask, float& OutDistanceM) const;
	/** The start check the simulator asks for, and the cover over the picture meanwhile. */
	void UpdateStartCheck(double Now);
	/**
	 * Whether a start spot is clear. SkidsMslM: the bottom of the skids (a start in the air), or
	 * NaN for a start on the ground. bKnown is false when the scenery there is not loaded.
	 */
	bool SpotClear(double Lat, double Lon, double SkidsMslM, AzosScene::ESpotWhy& Why, bool& bKnown) const;
	/** The nearest clear spot round a blocked one: metres north and east of it. */
	bool FindClearSpot(double Lat, double Lon, double SkidsMslM, double& NorthM, double& EastM) const;
	AzosCigi::FEvent SpotEvent() const;
	/** Where no terrain is loaded under the ownship: a flat ground at the simulator's height. */
	void UpdateFallbackGround(double Now);
	/** Height of the flat ground, m above mean sea level. */
	double FlatGroundMslM() const;
	/** The crash: sound, jolt, crash screen; closed when the simulator leaves the crash. */
	void UpdateCrash(double Now);
	/** The simulator's obstacles and the destination marker, as the host state has them. */
	void UpdateObstacles(double Now);
	// ---- the FMS route and the vision camera (AzosIGDirectorRoute.cpp) -----------------------------
	/** The route the simulator sends, drawn while Show route is on (the menu, ShowRoute). */
	void UpdateRoute(double Now);
	/** The vision camera's pictures while its inset is shown (I, the controller's R3, the menu). */
	void UpdateVisionCamera(double Now);
	void SetShowRoute(bool bOn, const TCHAR* Why);
	void SetVisionCamera(bool bOn, const TCHAR* Why);
	/** Whether the inset is drawn now: not under the menu, the crash screen, the cover or the help card. */
	bool VisionInsetShown() const;
	/** The inset at the bottom right, clear of the note, the HUD's bottom lines and the credits. */
	void DrawVisionInset(UCanvas* Canvas, UFont* Font, float S, double Now, const FBox2D* NoteRect);
	/** The vision computer's boxes over the picture (a layer of the inset). */
	void DrawSensedBoxes(UCanvas* Canvas, const FAzosVisionView& Vis) const;
	void PlayImpact();
	void ApplyJolt(double Now, FVector& Location, FRotator& Rotation) const;
	void ShowNote(const FString& Text, double Now, double Seconds);
	/** The mouse and input mode of an open menu (or of none). */
	void MenuInputMode(bool bOpen);

	FAzosCigiLink Link;
	FAzosHostState Host;
	FAzosTileBudget Budget;

	// settings
	int32 CigiPort = 47100;
	FString TilesetUrl;
	double ScreenSpaceError = 8.0;
	double ImageryScreenSpaceError = 2.0;
	int32 ImageryTextureSize = 2048;
	FTileLoading GoogleLoading;
	bool bLowTileEverywhere = false; // -AzosLowTileProfile: Google's profile on the Cesium world too (tests)
	bool bFrozenView = false;
	bool bTilesFrozen = false;
	bool bKeyInUrl = false;
	bool bAudio = true;
	float Volume = 0.8f;
	bool bBuildingCollision = true; // cameras keep clear of the OSM buildings (physics meshes)
	bool bSceneryCollision = true;  // hull contacts with the scenery are reported, start spots checked
	int32 CollisionViewPixels = 384; // size of the Cesium cameras at the ownship (0: none)
	int32 Monitor = 0;              // -AzosMonitor=<n>, 0 = leave the window as it is
	int32 MonitorStep = 0;
	FAzosDisplaySettings DisplaySettings;
	FString KeySource;
	bool bHaveKey = false; // the Google world with a key: the tile budget applies
	EWorldKind WorldKind = EWorldKind::Flat;
	FString TokenSource;
	FString FlatReason;
	bool bImageryFallback = false;  // Sentinel-2 instead of Bing
	bool bImagerySwitch = false;    // Bing refused: switch on the next frame
	bool bBuildingsFailed = false;
	bool bWorldDropped = false;     // the ground tileset failed: flat ground
	bool bGoogleCapped = false;

	UPROPERTY(VisibleAnywhere)
	USceneComponent* Root = nullptr;
	UPROPERTY(VisibleAnywhere)
	UCesiumGlobeAnchorComponent* GlobeAnchor = nullptr;
	UPROPERTY(VisibleAnywhere)
	UStaticMeshComponent* FlatGround = nullptr;
	UPROPERTY()
	ACesiumGeoreference* Georeference = nullptr;
	// the simulator's obstacles (index = slot) and the destination marker (AzosObstacles.h)
	UPROPERTY()
	TArray<class AAzosObstacle*> Obstacles;
	UPROPERTY()
	class AAzosObstacle* DestMarker = nullptr;
	int32 ObstaclesDrawn = 0;
	bool bDestDrawn = false;
	// the FMS route: its actor, the points drawn (0: none), when it is made again for the camera
	UPROPERTY()
	AAzosRoute* Route = nullptr;
	bool bShowRoute = true;
	int32 RouteDrawn = 0;
	double RouteNextBuild = 0.0;
	double RouteNextGround = 0.0;
	int32 RouteGroundNext = 0;
	bool bRouteDirty = false;
	FVector RouteBuiltEye = FVector::ZeroVector;
	float RouteBuiltFov = 0.0f;
	// the vision camera's inset: wanted (I, R3, the menu); the host's presses seen (-1: none yet)
	UPROPERTY()
	AAzosVisionCamera* VisionCamera = nullptr;
	bool bVisionCamera = false;
	int64 SeenVisionPresses = -1;
	FString VisionHost;
	double DestNextGroundCheck = 0.0;
	/** The ground: Google 3D Tiles or Cesium World Terrain (heights, datum, HOT). */
	UPROPERTY()
	ACesium3DTileset* Tileset = nullptr;
	UPROPERTY()
	ACesium3DTileset* Buildings = nullptr;
	UPROPERTY()
	UCesiumIonRasterOverlay* Imagery = nullptr;
	/** Maximum load distance of the tilesets (owned by them), fed the camera every frame. */
	UPROPERTY()
	TArray<UAzosTileExcluder*> Excluders;
	/** Live cockpit displays on the helicopter's screens (null when off or no screens). */
	UPROPERTY()
	UAzosCockpitDisplays* Displays = nullptr;
	/** The pilot guidance's overlay page over the picture (overlay.html?ig=1; null when off). */
	UPROPERTY()
	UAzosCockpitDisplays* GuidePage = nullptr;
	FAzosDisplaySettings GuideSettings;
	FString GuideUrl = TEXT("http://{host}:{port}/overlay.html?ig=1"); // [AzosIG] OverlayUrl, -AzosOverlayUrl=
	bool bGuideWanted = true;         // [AzosIG] Overlay, -AzosOverlay=
	bool bHintShown = false;          // "OPTIONS / Esc: menu and help" after the first picture
	bool bHintDue = false;            // ... once no other note is on the screen
	UPROPERTY()
	AAzosEnvironment* Environment = nullptr;
	UPROPERTY()
	AAzosHelicopter* Ownship = nullptr;
	UPROPERTY()
	AAzosCameraPawn* CameraPawn = nullptr;
	UPROPERTY()
	UAzosAuralPlayer* Aural = nullptr;

	// solid scenery
	TArray<int32> CollisionCameras;   // Cesium camera manager identifiers
	bool bHavePrevPose = false;       // the ownship's pose of the last frame (contacts in between)
	FTransform PrevPose;
	AzosScene::FContactFilter ContactFilter;
	bool bContact = false;            // a contact to report in this frame's message
	AzosCigi::FCollSegNotif Contact {};
	int64 ContactsReported = 0;
	int64 ContactFrames = 0;          // frames with any hull segment touching (before the filter)
	// start check and cover
	uint32 CheckSerialSeen = 0;
	bool bChecking = false;           // a check asked by the simulator is being worked on
	double CheckSince = 0.0;
	double CheckLoadedSince = -1.0;   // the tiles have been loaded since then
	AzosScene::FSpotAnswer Spot {};   // the answer sent in every message
	bool bCover = false;              // "Loading scenery" over the picture
	double CoverSince = 0.0;
	double CoverUntil = 0.0;          // it stays a moment after its reason has gone
	bool bFirstLoad = true;           // the first host frames: covered until the tiles are there
	double FirstLoadSince = -1.0;
	double FirstLoadS = 0.0;          // time of it, counted in frames (a frame that hangs counts as one short one)
	double LastCheckTick = 0.0;
	FString Note;                     // a short note at the bottom of the picture
	double NoteUntil = 0.0;
	bool bMovedNoteDue = false;
	AzosScene::ESpotWhy MovedWhy = AzosScene::ESpotWhy::None; // why the last start was moved
	// fallback ground
	bool bFallbackGround = false;
	double NoGroundSince = -1.0;      // no terrain under the ownship since then
	double GroundBackSince = -1.0;
	// crash
	bool bCrashed = false;
	bool bCrashScreen = false;
	double CrashAt = -2.0;            // time of the crash; -1 while flying, -2 without a simulator
	UPROPERTY()
	TArray<UAudioComponent*> ImpactSounds;
	// requests wait their turn: the simulator sees each for a few messages
	TArray<AzosIG::ERequest> RequestQueue;
	int32 RequestHold = 0;
	// statistics for the log
	double StatsMinClearM = TNumericLimits<double>::Max(); // lowest skids above the drawn terrain
	int32 StatsNoGround = 0;          // frames without terrain under the ownship
	int32 StatsUnderRoof = 0;         // frames with a building's roof straight above the ownship (inside one, or under a canopy)
	double StatsMinDrawnM = TNumericLimits<double>::Max(); // lowest skids above the drawn terrain as the ownship was drawn

	// menu, requests and aural alerts
	FAzosMenu Menu;
	uint32 SeenMenu[AzosIG::MenuKeys] = {};
	bool bMenuSeen = false;           // the host's counters are known (their first values are not presses)
	FString MenuHost;                 // the simulator whose counters those are
	uint16 RequestSerial = 0;
	AzosIG::ERequest RequestCode = AzosIG::ERequest::None;
	double QuitAt = -1.0;             // quit once the host has had the request
	uint32 SeenAuralSerial = 0;
	bool bAuralSeen = false;

	// ground and camera guards
	double OwnRaiseM = 0.0;           // the ownship drawn this much higher than the host says
	int64 HotTraced = 0;
	int64 HotSampled = 0;
	// after the ownship jumps (a start somewhere else) its terrain answers wait for the detailed tiles
	bool bHaveOwnAsk = false;
	double OwnAskLat = 0.0;
	double OwnAskLon = 0.0;
	bool bHotHold = false;
	double HotHoldSince = 0.0;
	double HotHeldS = 0.0;            // frame time held (a frame counts at most HotHoldFrameS: a frozen IG loads nothing)
	float ChaseLookYaw = 0.0f;        // the controller's look in the chase view, back to 0 when released
	float ChaseLookPitch = 0.0f;

	// HOT and datum
	TMap<uint16, FHotSlot> HotSlots;
	double OwnGroundEllipsoidM = TNumericLimits<double>::Max();
	bool bOwnGroundValid = false;
	bool bDatumKnown = false;
	bool bDatumInFlight = false;
	double DatumM = 0.0;
	double DatumNextTry = 0.0;
	double DatumLat = 1000.0;
	double DatumLon = 1000.0;
	double DatumElev = 0.0;
	bool bTilesFailed = false;
	double AppliedLat = 1000.0;
	double AppliedLon = 1000.0;
	double AppliedElev = 0.0;
	double AppliedGeoid = 0.0;

	// screenshots for verification
	FString ShotDir;
	double ShotEveryS = 10.0;
	double NextShot = 0.0;
	double ShotSwitchAt = 0.0;
	int32 ShotCount = 0;
	FString PendingShot;          // requested picture waiting for the tiles to load
	double TestHoleUntil = 0.0;   // a test's request "hole <seconds>": no terrain is found until then, as where tiles failed to load
	double PendingShotSince = 0.0;
	int64 PendingShotRequests = 0;   // request counts when it was asked for
	int64 PendingShotGoogle = 0;

	// frames
	uint32 IgFrame = 0;
	double FrameRate = 0.0;
	double StatsStart = 0.0;
	int32 StatsFrames = 0;
	double StatsWorstS = 0.0;

	// views
	AzosIG::EView View = AzosIG::EView::Chase;
	uint32 SeenViewSerial = 0;
	bool bLocalView = false;
	bool bHud = false; // the status text: H or the menu
	float HeadYaw = 0.0f;
	float HeadPitch = 0.0f;
	float CockpitZoom = 1.0f;
	// glance at the panel (cockpit view, the ground station's P key): wanted; progress 0 (resting
	// look) .. 1 (the panel); the look last drawn; the P key press; the host's presses seen (-1 none)
	bool bGlance = false;
	float GlanceK = 0.0f;
	float LookYaw = 0.0f;
	float LookPitch = 0.0f;
	float LookFov = 0.0f;
	double GlanceKeyAt = -1.0;
	bool bGlanceKeyOn = false;
	int64 SeenGlanceCount = -1;
	FString GlanceHost; // the simulator whose count that is
	double ChaseHeading = 0.0;
	bool bChaseInit = false;
	double ChaseDistanceM = 22.0;
	double OrbitYaw = 0.0;
	double OrbitPitch = 15.0;
	double OrbitDistanceM = 30.0;
	double OrbitIdle = 0.0;
	double TowerZoom = 1.0;
	FVector FreeLocation = FVector::ZeroVector;
	FRotator FreeRotation = FRotator::ZeroRotator;
	double FreeSpeedMps = 25.0;
	bool bFreeInit = false;
	float MouseX = 0.0f;
	float MouseY = 0.0f;
	float Wheel = 0.0f;
	FVector LastCameraLocation = FVector::ZeroVector;
	FRotator LastCameraRotation = FRotator::ZeroRotator;
	float LastCameraFov = 90.0f;
};
