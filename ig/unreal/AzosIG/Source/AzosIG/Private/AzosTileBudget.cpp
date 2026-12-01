// Daily budget of Google Photorealistic 3D Tiles requests. See AzosTileBudget.h.
#include "AzosTileBudget.h"

#include "AzosIG.h"
#include "Dom/JsonObject.h"
#include "HAL/PlatformProcess.h"
#include "HttpManager.h"
#include "HttpModule.h"
#include "Interfaces/IHttpRequest.h"
#include "Misc/DateTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"

#include <atomic>

namespace
{
	const TCHAR* const GoogleTilesHost = TEXT("://tile.googleapis.com/");
	const TCHAR* const UsageFolder = TEXT("AzosIG");
	const TCHAR* const UsageFileName = TEXT("google_tiles_usage.json");
	const TCHAR* const DateField = TEXT("utcDate");
	const TCHAR* const RequestsField = TEXT("requests");
	constexpr double FlushEveryS = 5.0;

	/** Requests counted by the HTTP hook (any thread) and not yet added to the file. */
	std::atomic<int64> GPending { 0 };

	void OnRequestAdded(const FHttpRequestRef& Request)
	{
		if (Request->GetURL().Contains(GoogleTilesHost, ESearchCase::IgnoreCase))
		{
			GPending.fetch_add(1);
		}
	}

	/** Today's count in the usage file, or -1 when the file is missing, unreadable or of another day. */
	int64 ReadCount(const FString& File, const FString& Date)
	{
		FString Text;
		if (!FFileHelper::LoadFileToString(Text, *File))
		{
			return -1;
		}
		TSharedPtr<FJsonObject> Json;
		const TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(Text);
		FString FileDate;
		double Requests = 0.0;
		if (!FJsonSerializer::Deserialize(Reader, Json) || !Json.IsValid() || !Json->TryGetStringField(DateField, FileDate) ||
			!Json->TryGetNumberField(RequestsField, Requests) || FileDate != Date || Requests < 0.0)
		{
			return -1;
		}
		return static_cast<int64>(Requests);
	}
}

FString FAzosTileBudget::UtcDate()
{
	return FDateTime::UtcNow().ToString(TEXT("%Y-%m-%d"));
}

void FAzosTileBudget::Start(int32 DailyCap)
{
	Cap = DailyCap;
	Date = UtcDate();
	File = FPaths::Combine(FPlatformProcess::UserSettingsDir(), UsageFolder, UsageFileName);
	Stored = FMath::Max<int64>(ReadCount(File, Date), 0);
	GPending.store(0);
	FHttpModule::Get().GetHttpManager().SetRequestAddedDelegate(FHttpManagerRequestAddedDelegate::CreateStatic(&OnRequestAdded));
	bStarted = true;
	NextFlush = 0.0;
	UE_LOG(LogAzosIG, Display, TEXT("Google 3D Tiles budget: %lld requests today (%s UTC), daily cap %d%s; counted in %s"),
		Stored, *Date, Cap, Cap <= 0 ? TEXT(" (Google disabled)") : TEXT(""), *File);
}

void FAzosTileBudget::Stop()
{
	if (!bStarted)
	{
		return;
	}
	FHttpModule::Get().GetHttpManager().SetRequestAddedDelegate(FHttpManagerRequestAddedDelegate());
	Flush();
	bStarted = false;
}

int64 FAzosTileBudget::GetToday() const
{
	return Stored + GPending.load();
}

void FAzosTileBudget::Tick(double Now)
{
	if (!bStarted || Now < NextFlush)
	{
		return;
	}
	NextFlush = Now + FlushEveryS;
	if (GPending.load() > 0)
	{
		Flush();
	}
	const FString Today = UtcDate();
	if (Today != Date)
	{
		UE_LOG(LogAzosIG, Display, TEXT("Google 3D Tiles budget: new UTC day %s (%lld requests on %s)"), *Today, Stored, *Date);
		Date = Today;
		Stored = FMath::Max<int64>(ReadCount(File, Date), 0);
	}
}

void FAzosTileBudget::Flush()
{
	const int64 New = GPending.exchange(0);
	// Another IG may have added to the file meanwhile; never go below what this one has seen.
	Stored = FMath::Max(Stored, ReadCount(File, Date)) + New;
	const FString Text = FString::Printf(TEXT("{\"%s\": \"%s\", \"%s\": %lld}\n"), DateField, *Date, RequestsField, Stored);
	if (!FFileHelper::SaveStringToFile(Text, *File))
	{
		static bool bReported = false;
		if (!bReported)
		{
			UE_LOG(LogAzosIG, Error, TEXT("Google 3D Tiles budget: cannot write %s (the count is kept in memory only)"), *File);
			bReported = true;
		}
	}
}
