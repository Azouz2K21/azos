// Budget of Google Photorealistic 3D Tiles requests. See AzosTileBudget.h and
// docs/design/google-tiles-budget.md.
#include "AzosTileBudget.h"

#include "AzosIG.h"
#include "Dom/JsonObject.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformProcess.h"
#include "HAL/PlatformTime.h"
#include "HttpManager.h"
#include "HttpModule.h"
#include "Interfaces/IHttpRequest.h"
#include "Misc/DateTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

#if PLATFORM_WINDOWS
#include "Windows/WindowsHWrapper.h"
#endif

#include <atomic>

namespace
{
	const TCHAR* const GoogleTilesHost = TEXT("://tile.googleapis.com/");
	const TCHAR* const UsageFolder = TEXT("AzosIG");
	const TCHAR* const UsageFileName = TEXT("google_tiles_usage.json");
	constexpr int32 FileVersion = 1;
	constexpr double SyncEveryS = 2.0;      // add the pending delta to the file at most this often
	constexpr int32 KeepDays = 62;
	constexpr int32 KeepMonths = 24;
	constexpr int32 MonthKeyChars = 7;      // "YYYY-MM"
	constexpr int32 RenameAttempts = 5;     // another client may have the file open for a moment
	constexpr float RenameRetryS = 0.005f;
	const TCHAR* const LockSuffix = TEXT(".lock");
	constexpr int32 LockAttempts = 20;      // 20 x 5 ms, then go on without the lock
	constexpr float LockRetryS = 0.005f;
	constexpr double LockStaleS = 5.0;      // a lock older than this was left by a client that died

	/** Exclusive lock around read-add-write, so that two clients cannot lose each other's counts:
	 *  <file>.lock created with "create new" (Windows deletes it when this process closes it or dies). */
	class FUsageLock
	{
	public:
		explicit FUsageLock(const FString& File)
		{
#if PLATFORM_WINDOWS
			const FString Path = File + LockSuffix;
			for (int32 Attempt = 0; Attempt < LockAttempts; ++Attempt)
			{
				Handle = ::CreateFileW(*Path, GENERIC_WRITE, 0, nullptr, CREATE_NEW, FILE_ATTRIBUTE_TEMPORARY | FILE_FLAG_DELETE_ON_CLOSE, nullptr);
				if (Handle != INVALID_HANDLE_VALUE)
				{
					return;
				}
				const FDateTime Made = IFileManager::Get().GetTimeStamp(*Path);
				if (Made != FDateTime::MinValue() && (FDateTime::UtcNow() - Made).GetTotalSeconds() > LockStaleS)
				{
					IFileManager::Get().Delete(*Path, false, true, true);
				}
				FPlatformProcess::Sleep(LockRetryS);
			}
#endif
		}
		~FUsageLock()
		{
#if PLATFORM_WINDOWS
			if (Handle != INVALID_HANDLE_VALUE)
			{
				::CloseHandle(Handle);
			}
#endif
		}
		FUsageLock(const FUsageLock&) = delete;
		FUsageLock& operator=(const FUsageLock&) = delete;

	private:
#if PLATFORM_WINDOWS
		HANDLE Handle = INVALID_HANDLE_VALUE;
#endif
	};

	/** Requests counted by the HTTP hook (any thread) and not yet added to the file. */
	std::atomic<int64> GPending { 0 };
	/** Requests since the hook went in: to Google, to any host (cache hits make no request). */
	std::atomic<int64> GRunGoogle { 0 };
	std::atomic<int64> GRunAll { 0 };
	std::atomic<bool> GCounting { false }; // only Start (Google with a key) adds to the file

	void OnRequestAdded(const FHttpRequestRef& Request)
	{
		GRunAll.fetch_add(1);
		if (Request->GetURL().Contains(GoogleTilesHost, ESearchCase::IgnoreCase))
		{
			GRunGoogle.fetch_add(1);
			if (GCounting)
			{
				GPending.fetch_add(1);
			}
		}
	}

	FString UtcDay()
	{
		return FDateTime::UtcNow().ToString(TEXT("%Y-%m-%d"));
	}

	bool ReadCounts(const TSharedPtr<FJsonObject>& Object, TMap<FString, int64>& Out)
	{
		if (!Object.IsValid())
		{
			return false;
		}
		for (const TPair<FString, TSharedPtr<FJsonValue>>& It : Object->Values)
		{
			double N = 0.0;
			if (!It.Value.IsValid() || !It.Value->TryGetNumber(N) || N < 0.0)
			{
				return false;
			}
			Out.Add(It.Key, static_cast<int64>(N));
		}
		return true;
	}

	void WriteCounts(const TMap<FString, int64>& In, int32 Keep, FString& Out)
	{
		TArray<FString> Keys;
		In.GetKeys(Keys);
		Keys.Sort([](const FString& A, const FString& B) { return A > B; }); // newest first
		if (Keys.Num() > Keep)
		{
			Keys.SetNum(Keep);
		}
		Keys.Sort();
		for (int32 I = 0; I < Keys.Num(); ++I)
		{
			Out += FString::Printf(TEXT("%s\"%s\":%lld"), I == 0 ? TEXT("") : TEXT(","), *Keys[I], In.FindRef(Keys[I]));
		}
	}

	/** Replace File with Text: temporary file, then rename over (atomic on Windows). */
	bool WriteAtomic(const FString& File, const FString& Text)
	{
		const FString Temp = FString::Printf(TEXT("%s.%u.tmp"), *File, FPlatformProcess::GetCurrentProcessId());
		if (!FFileHelper::SaveStringToFile(Text, *Temp, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
		{
			return false;
		}
		for (int32 Attempt = 0; Attempt < RenameAttempts; ++Attempt)
		{
#if PLATFORM_WINDOWS
			if (::MoveFileExW(*Temp, *File, MOVEFILE_REPLACE_EXISTING | MOVEFILE_WRITE_THROUGH))
			{
				return true;
			}
#else
			if (IFileManager::Get().Move(*File, *Temp, true, true, false, true))
			{
				return true;
			}
#endif
			FPlatformProcess::Sleep(RenameRetryS);
		}
		IFileManager::Get().Delete(*Temp, false, true, true);
		return false;
	}
}

bool FAzosTileBudget::ParseUsage(const FString& Text, FUsage& Out)
{
	Out = FUsage();
	TSharedPtr<FJsonObject> Json;
	const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Text);
	if (!FJsonSerializer::Deserialize(Reader, Json) || !Json.IsValid())
	{
		return false;
	}
	if (Json->HasField(TEXT("version")))
	{
		const TSharedPtr<FJsonObject>* Days = nullptr;
		const TSharedPtr<FJsonObject>* Months = nullptr;
		return Json->TryGetObjectField(TEXT("days"), Days) && Json->TryGetObjectField(TEXT("months"), Months) && ReadCounts(*Days, Out.Days) &&
			ReadCounts(*Months, Out.Months);
	}
	// First format (one day): {"utcDate": "YYYY-MM-DD", "requests": n}
	FString Date;
	double Requests = 0.0;
	if (Json->TryGetStringField(TEXT("utcDate"), Date) && Json->TryGetNumberField(TEXT("requests"), Requests) && Requests >= 0.0 &&
		Date.Len() > MonthKeyChars)
	{
		Out.Days.Add(Date, static_cast<int64>(Requests));
		Out.Months.Add(Date.Left(MonthKeyChars), static_cast<int64>(Requests));
		Out.bFirstFormat = true;
		return true;
	}
	return false;
}

FString FAzosTileBudget::FormatUsage(const FUsage& Usage)
{
	FString Text = FString::Printf(TEXT("{\"version\":%d,\"days\":{"), FileVersion);
	WriteCounts(Usage.Days, KeepDays, Text);
	Text += TEXT("},\"months\":{");
	WriteCounts(Usage.Months, KeepMonths, Text);
	Text += TEXT("}}\n");
	return Text;
}

bool FAzosTileBudget::ReadFile(FUsage& Out, bool& bExists) const
{
	Out = FUsage();
	bExists = FPaths::FileExists(File);
	if (!bExists)
	{
		return true;
	}
	FString Text;
	return FFileHelper::LoadFileToString(Text, *File) && ParseUsage(Text, Out);
}

void FAzosTileBudget::Start(int32 InMonthlyCap, int32 InDailyCap)
{
	MonthlyCap = InMonthlyCap;
	DailyCap = InDailyCap;
	File = FPaths::Combine(FPlatformProcess::UserSettingsDir(), UsageFolder, UsageFileName);
	IFileManager::Get().MakeDirectory(*FPaths::GetPath(File), true);
	GPending.store(0);
	bStarted = true;
	Sync();
	NextSync = FPlatformTime::Seconds() + SyncEveryS;
	Hook();
	GCounting = true;
	UE_LOG(LogAzosIG, Display, TEXT("Google 3D Tiles budget: %lld today (%s UTC), %lld this month; caps: month %d, day %s; counted in %s"),
		GetToday(), *Day, GetMonth(), MonthlyCap, DailyCap < 0 ? TEXT("none") : *FString::FromInt(DailyCap), *File);
}

void FAzosTileBudget::Stop()
{
	if (!bStarted)
	{
		return;
	}
	GCounting = false;
	Unhook();
	Sync();
	bStarted = false;
}

void FAzosTileBudget::Hook()
{
	FHttpModule::Get().GetHttpManager().SetRequestAddedDelegate(FHttpManagerRequestAddedDelegate::CreateStatic(&OnRequestAdded));
}

void FAzosTileBudget::Unhook()
{
	FHttpModule::Get().GetHttpManager().SetRequestAddedDelegate(FHttpManagerRequestAddedDelegate());
}

int64 FAzosTileBudget::GetRunGoogleRequests()
{
	return GRunGoogle.load();
}

int64 FAzosTileBudget::GetRunRequests()
{
	return GRunAll.load();
}

void FAzosTileBudget::Tick(double Now)
{
	if (!bStarted || Now < NextSync)
	{
		return;
	}
	NextSync = Now + SyncEveryS;
	Sync();
}

void FAzosTileBudget::Sync()
{
	const FString NowDay = UtcDay();
	const FString NowMonth = NowDay.Left(MonthKeyChars);
	if (NowDay != Day)
	{
		FileDay = 0; // a new UTC day (until the file says otherwise)
	}
	if (NowMonth != Month)
	{
		FileMonth = 0;
	}
	Day = NowDay;
	Month = NowMonth;
	FUsage Usage;
	bool bExists = false;
	const FUsageLock Lock(File);
	if (!ReadFile(Usage, bExists))
	{
		// Never overwrite a file that cannot be read: keep counting in memory and try again.
		if (!bReportedRead)
		{
			UE_LOG(LogAzosIG, Error, TEXT("Google 3D Tiles budget: cannot read %s (counting in memory; the caps still apply)"), *File);
			bReportedRead = true;
		}
		return;
	}
	const int64 Delta = GPending.exchange(0);
	if (Delta > 0 || Usage.bFirstFormat) // the first format is rewritten in the current one
	{
		Usage.Days.FindOrAdd(Day) += Delta;
		Usage.Months.FindOrAdd(Month) += Delta;
		if (!WriteAtomic(File, FormatUsage(Usage)))
		{
			GPending.fetch_add(Delta); // keep it for the next try
			Usage.Days.FindOrAdd(Day) -= Delta;
			Usage.Months.FindOrAdd(Month) -= Delta;
			if (!bReportedWrite)
			{
				UE_LOG(LogAzosIG, Error, TEXT("Google 3D Tiles budget: cannot write %s (counting in memory; the caps still apply)"), *File);
				bReportedWrite = true;
			}
		}
	}
	FileDay = Usage.Days.FindRef(Day);
	FileMonth = Usage.Months.FindRef(Month);
}

int64 FAzosTileBudget::GetToday() const
{
	return FileDay + GPending.load();
}

int64 FAzosTileBudget::GetMonth() const
{
	return FileMonth + GPending.load();
}

FAzosTileBudget::ELimit FAzosTileBudget::GetLimit() const
{
	if (MonthlyCap == 0)
	{
		return ELimit::MonthlyDisabled;
	}
	if (DailyCap == 0)
	{
		return ELimit::DailyDisabled;
	}
	if (GetMonth() >= MonthlyCap)
	{
		return ELimit::Monthly;
	}
	if (DailyCap > 0 && GetToday() >= DailyCap)
	{
		return ELimit::Daily;
	}
	return ELimit::None;
}
