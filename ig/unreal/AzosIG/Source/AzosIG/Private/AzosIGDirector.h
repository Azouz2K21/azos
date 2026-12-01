// The image generator's main loop: receives the host's CIGI frames, places the world (Cesium
// georeference, Google Photorealistic 3D Tiles or a flat ground), the ownship, the environment and
// the camera, answers Start of Frame and HAT/HOT, and fits the datum (docs/icd/cigi-ig.md).
//
// The Google Map Tiles key is read at run time (environment variable AZOS_GOOGLE_MAP_TILES_KEY,
// -AzosConfig=<file> or groundstation/local_config.json {"googleMapTilesKey": "..."}); it is sent
// in a request header and never logged or shown. Google requests are counted per UTC day and month
// in a file shared with the other clients and capped (FAzosTileBudget, "googleTilesMonthlyCap",
// "googleTilesDailyCap"): at a cap the IG falls back to the flat ground.
#pragma once

#include "AzosCigiLink.h"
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

UCLASS()
class AAzosIGDirector : public AActor
{
	GENERATED_BODY()

public:
	AAzosIGDirector();
	virtual void Tick(float DeltaSeconds) override;

	/** Status lines for the HUD (empty when hidden with H). */
	void GetStatusLines(TArray<FString>& Out) const;
	/** Google 3D Tiles requests today and the cap, drawn near the attribution (empty without a key). */
	FString GetTileBudgetLine() const;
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
	bool ReadGoogleKey(FString& Key);
	/** A cap: -<Option><n>, then the environment variable, then <Field> in local_config.json, else Default. */
	int32 ReadCap(const TCHAR* Field, const TCHAR* Option, const TCHAR* EnvironmentVariable, int32 Default, FString& Source) const;
	/** Why Google is off (monthly/daily cap reached or disabled), for the screen and the log. */
	FString DescribeLimit() const;
	void SetupWorld(const FString& Key);
	void CreateTileset(const FString& Key);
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
	void HandleInput(float Dt);
	void UpdateCamera(float Dt);
	/** Verification: -AzosShotDir=<dir> [-AzosShotEvery=<s>] saves a picture of each view in turn;
	 *  -AzosShotEvery=0 saves one when <dir>/request.txt appears (its text names the picture). */
	void UpdateScreenshots(double Now);
	/** Height of mean sea level above the ellipsoid at the origin, m. */
	double Geoid() const;

	FAzosCigiLink Link;
	FAzosHostState Host;
	FAzosTileBudget Budget;

	// settings
	int32 CigiPort = 47100;
	FString TilesetUrl;
	double ScreenSpaceError = 8.0;
	bool bKeyInUrl = false;
	bool bAudio = true;
	FString KeySource;
	bool bHaveKey = false;
	bool bGoogleCapped = false;

	UPROPERTY(VisibleAnywhere)
	USceneComponent* Root = nullptr;
	UPROPERTY(VisibleAnywhere)
	UCesiumGlobeAnchorComponent* GlobeAnchor = nullptr;
	UPROPERTY(VisibleAnywhere)
	UStaticMeshComponent* FlatGround = nullptr;
	UPROPERTY()
	ACesiumGeoreference* Georeference = nullptr;
	UPROPERTY()
	ACesium3DTileset* Tileset = nullptr;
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
