// Budget of Google Photorealistic 3D Tiles requests (Google bills them per tile: 1,000 free a
// month, then about $6 per 1,000). Design: docs/design/google-tiles-budget.md.
//
// Every HTTP request to tile.googleapis.com that the engine makes (Cesium for Unreal loads tiles
// through the engine's HTTP module) is counted by a hook on the HTTP manager, from any thread.
// The counts live in ONE file shared by every client on the computer (this IG, other IGs, the
// simulator's endpoint for the browser ground station):
//   %LOCALAPPDATA%\AzosIG\google_tiles_usage.json
//   {"version":1,"days":{"YYYY-MM-DD":n,...},"months":{"YYYY-MM":n,...}}   (UTC; 62 days, 24 months)
// This client keeps its own pending delta and adds it to the file at most every 2 s and at exit
// (read, add, write a temporary file, rename it over the old one). The caps are checked against
// the file's totals plus the pending delta. Only URLs' host names are looked at: the key (sent in
// a header) is never read here.
#pragma once

#include "CoreMinimal.h"

class FAzosTileBudget
{
public:
	static constexpr int32 DefaultMonthlyCap = 900; // under the 1,000 free tiles a month
	static constexpr int32 NoLimit = -1;           // daily cap absent

	enum class ELimit : uint8
	{
		None,
		MonthlyDisabled, // monthly cap 0
		DailyDisabled,   // daily cap 0
		Monthly,
		Daily
	};

	/** Read the file and start counting. MonthlyCap >= 0; DailyCap >= 0 or NoLimit. */
	void Start(int32 InMonthlyCap, int32 InDailyCap);
	/** Write the pending count and stop counting. */
	void Stop();
	/** Count requests in this process (any world; Start does it too). Unhook removes the hook. */
	static void Hook();
	static void Unhook();
	/** HTTP requests since the hook went in: to tile.googleapis.com, to any host. Cached answers
	 *  (Cesium's request cache) make no request and are not counted. */
	static int64 GetRunGoogleRequests();
	static int64 GetRunRequests();
	/** Game thread, every frame: every 2 s adds the pending count to the file or re-reads it. */
	void Tick(double Now);

	/** Requests today / this month (UTC), all clients, including this one's pending ones. */
	int64 GetToday() const;
	int64 GetMonth() const;
	int32 GetMonthlyCap() const { return MonthlyCap; }
	int32 GetDailyCap() const { return DailyCap; }
	/** The limit that stops Google now, or None. */
	ELimit GetLimit() const;
	bool IsExhausted() const { return GetLimit() != ELimit::None; }
	const FString& GetFile() const { return File; }

	/** Usage file contents: day and month counts. */
	struct FUsage
	{
		TMap<FString, int64> Days;
		TMap<FString, int64> Months;
		bool bFirstFormat = false; // read from {"utcDate","requests"}
	};
	/** Parse the usage file (also the first format {"utcDate","requests"}); false when unreadable. */
	static bool ParseUsage(const FString& Text, FUsage& Out);
	/** The usage file's text, keeping the newest 62 days and 24 months. */
	static FString FormatUsage(const FUsage& Usage);

private:
	/** Read the file: false when it exists but cannot be read or parsed (then nothing is written). */
	bool ReadFile(FUsage& Out, bool& bExists) const;
	/** Add the pending delta to the file (or only re-read it when there is none). */
	void Sync();

	int32 MonthlyCap = DefaultMonthlyCap;
	int32 DailyCap = NoLimit;
	FString File;
	FString Day;   // YYYY-MM-DD (UTC) of the totals below
	FString Month; // YYYY-MM
	int64 FileDay = 0;
	int64 FileMonth = 0;
	double NextSync = 0.0;
	bool bStarted = false;
	bool bReportedRead = false;
	bool bReportedWrite = false;
};
