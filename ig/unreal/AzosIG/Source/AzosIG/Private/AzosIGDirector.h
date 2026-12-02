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
#pragma once

#include "AzosCigiLink.h"
#include "AzosCockpitDisplays.h"
#include "AzosHostState.h"
#include "AzosTileBudget.h"
#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "AzosIGDirector.generated.h"

class ACesiumGeoreference;
class ACesium3DTileset;
class UCesiumGlobeAnchorComponent;
class UStaticMeshComponent;
class AAzosEnvironment;
class AAzosHelicopter;
class AAzosCameraPawn;
struct FCesiumSampleHeightResult;
struct FCesium3DTilesetLoadFailureDetails;
struct FCesiumRasterOverlayLoadFailureDetails;
class UCesiumIonRasterOverlay;
class UAzosTileExcluder;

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
	void ServiceHot(const TArray<AzosCigi::FHotReq>& Requests);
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
	void SetTilesFrozen(bool bFrozen);
	/** Height of mean sea level above the ellipsoid at the origin, m. */
	double Geoid() const;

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
	UPROPERTY()
	AAzosEnvironment* Environment = nullptr;
	UPROPERTY()
	AAzosHelicopter* Ownship = nullptr;
	UPROPERTY()
	AAzosCameraPawn* CameraPawn = nullptr;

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
	bool bHud = true;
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
};
