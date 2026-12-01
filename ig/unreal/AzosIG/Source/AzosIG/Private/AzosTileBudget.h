// Daily budget of Google Photorealistic 3D Tiles requests (Google bills them per request).
//
// Every HTTP request to tile.googleapis.com that the engine makes (Cesium for Unreal loads tiles
// through the engine's HTTP module) is counted by a hook on the HTTP manager, from any thread.
// The count is kept per calendar day (UTC) in
//   %LOCALAPPDATA%\AzosIG\google_tiles_usage.json   {"utcDate": "2026-12-01", "requests": 812}
// shared by every IG on the computer (editor and packaged builds), outside the repository.
// The daily cap comes from groundstation/local_config.json "googleTilesDailyCap" (default 2000,
// 0 = Google disabled); AAzosIGDirector stops the tiles when it is reached.
// Only URLs' host names are looked at: the key (in a header) is never read here.
#pragma once

#include "CoreMinimal.h"

class FAzosTileBudget
{
public:
	static constexpr int32 DefaultDailyCap = 2000;

	/** Read today's count from the file and start counting. */
	void Start(int32 DailyCap);
	/** Write the count and stop counting. */
	void Stop();
	/** Game thread, every frame: writes the count now and then, follows the UTC date. */
	void Tick(double Now);

	/** Requests to Google today (UTC), this computer. */
	int64 GetToday() const;
	int32 GetCap() const { return Cap; }
	/** Cap reached (or Google disabled with a cap of 0). */
	bool IsExhausted() const { return Cap <= 0 || GetToday() >= Cap; }
	const FString& GetDate() const { return Date; }
	const FString& GetFile() const { return File; }

private:
	static FString UtcDate();
	/** Add this session's new requests to the file (merging with other IGs). */
	void Flush();

	int32 Cap = DefaultDailyCap;
	FString Date;
	FString File;
	int64 Stored = 0;        // today's count in the file at the last flush
	double NextFlush = 0.0;
	bool bStarted = false;
};
