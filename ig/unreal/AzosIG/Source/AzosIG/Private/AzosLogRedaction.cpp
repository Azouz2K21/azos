// See AzosLogRedaction.h.
#include "AzosLogRedaction.h"

#include "AzosIG.h"
#include "CoreGlobals.h"
#include "HAL/PlatformOutputDevices.h"
#include "Misc/OutputDevice.h"
#include "Misc/OutputDeviceConsole.h"
#include "Misc/OutputDeviceRedirector.h"
#include "Misc/ScopeRWLock.h"

namespace
{
	const TCHAR* const Redacted = TEXT("<redacted>");
	constexpr int32 MinSecretChars = 8;                 // shorter values would hide ordinary words
	// URL query parameters whose value is cut off (only right after '?' or '&')
	const TCHAR* const UrlParams[] = { TEXT("access_token="), TEXT("key=") };
	const TCHAR* const BearerPrefix = TEXT("Bearer ");  // an Authorization header
	const TCHAR* const JsonTokenName = TEXT("\"accessToken\"");
	// Words one of which a line needs before it is searched any further (most lines have none)
	const TCHAR* const Triggers[] = { TEXT("key="), TEXT("token"), TEXT("Bearer ") };

	FRWLock SecretsLock;
	TArray<FString> Secrets;  // guarded by SecretsLock: read by the logging threads

	struct FInstalled
	{
		FOutputDevice* Original;
		FOutputDevice* Filter;
	};
	TArray<FInstalled> Installed;  // game thread only

	bool IsValueEnd(TCHAR C)
	{
		return C == TEXT('&') || C == TEXT('"') || C == TEXT('\'') || C == TEXT('<') || C == TEXT('>') || C == TEXT(')') || C == TEXT(']') ||
			C == TEXT(',') || C == TEXT(';') || C == TEXT('#') || FChar::IsWhitespace(C);
	}

	/** Replaces S[From, End) by <redacted>; returns the index after it. */
	int32 ReplaceSpan(FString& S, int32 From, int32 End)
	{
		S.RemoveAt(From, End - From, EAllowShrinking::No);
		S.InsertAt(From, FString(Redacted));
		return From + FCString::Strlen(Redacted);
	}

	/** Cuts off the value after every Name for which Accept(S, index of Name) holds. */
	template <typename FAccept>
	void RedactAfter(FString& S, const TCHAR* Name, FAccept Accept)
	{
		const int32 NameLen = FCString::Strlen(Name);
		int32 From = 0;
		for (;;)
		{
			const int32 At = S.Find(Name, ESearchCase::IgnoreCase, ESearchDir::FromStart, From);
			if (At == INDEX_NONE)
			{
				return;
			}
			const int32 ValueAt = At + NameLen;
			int32 End = ValueAt;
			while (End < S.Len() && !IsValueEnd(S[End]))
			{
				++End;
			}
			From = (End > ValueAt && Accept(S, At)) ? ReplaceSpan(S, ValueAt, End) : ValueAt;
		}
	}

	/** "accessToken": "<value>" in JSON (a body Cesium may quote in a message). */
	void RedactJsonToken(FString& S)
	{
		int32 From = 0;
		for (;;)
		{
			const int32 At = S.Find(JsonTokenName, ESearchCase::IgnoreCase, ESearchDir::FromStart, From);
			if (At == INDEX_NONE)
			{
				return;
			}
			int32 I = At + FCString::Strlen(JsonTokenName);
			while (I < S.Len() && FChar::IsWhitespace(S[I]))
			{
				++I;
			}
			if (I < S.Len() && S[I] == TEXT(':'))
			{
				++I;
			}
			while (I < S.Len() && FChar::IsWhitespace(S[I]))
			{
				++I;
			}
			if (I < S.Len() && S[I] == TEXT('"'))
			{
				const int32 ValueAt = I + 1;
				int32 End = ValueAt;
				while (End < S.Len() && S[End] != TEXT('"'))
				{
					++End;
				}
				I = End > ValueAt ? ReplaceSpan(S, ValueAt, End) : ValueAt;
			}
			From = FMath::Max(I, At + 1);
		}
	}

	bool RedactWith(const TCHAR* Line, const TArray<FString>& Hidden, FString& Out)
	{
		bool bSecret = false;
		for (const FString& Secret : Hidden)
		{
			if (FCString::Strstr(Line, *Secret) != nullptr)
			{
				bSecret = true;
				break;
			}
		}
		bool bTrigger = false;
		for (const TCHAR* Word : Triggers)
		{
			bTrigger = bTrigger || FCString::Stristr(Line, Word) != nullptr; // anywhere (Strifind wants a word start)
		}
		if (!bSecret && !bTrigger)
		{
			return false;
		}
		Out = Line;
		for (const FString& Secret : Hidden)
		{
			Out.ReplaceInline(*Secret, Redacted, ESearchCase::CaseSensitive);
		}
		for (const TCHAR* Param : UrlParams)
		{
			RedactAfter(Out, Param, [](const FString& S, int32 At) { return At > 0 && (S[At - 1] == TEXT('?') || S[At - 1] == TEXT('&')); });
		}
		RedactAfter(Out, BearerPrefix, [](const FString&, int32) { return true; });
		RedactJsonToken(Out);
		return !Out.Equals(Line, ESearchCase::CaseSensitive);
	}

	/** Passes every line on to the device it replaces, redacted. */
	class FRedactingOutputDevice final : public FOutputDevice
	{
	public:
		explicit FRedactingOutputDevice(FOutputDevice* InInner) : Inner(InInner) {}

		virtual void Serialize(const TCHAR* V, ELogVerbosity::Type Verbosity, const FName& Category) override
		{
			FString Clean;
			Inner->Serialize(AzosLogRedaction::Redact(V, Clean) ? *Clean : V, Verbosity, Category);
		}
		virtual void Serialize(const TCHAR* V, ELogVerbosity::Type Verbosity, const FName& Category, const double Time) override
		{
			FString Clean;
			Inner->Serialize(AzosLogRedaction::Redact(V, Clean) ? *Clean : V, Verbosity, Category, Time);
		}
		virtual void Flush() override { Inner->Flush(); }
		virtual void TearDown() override { Inner->TearDown(); }
		virtual void Dump(FArchive& Ar) override { Inner->Dump(Ar); }
		virtual bool IsMemoryOnly() const override { return Inner->IsMemoryOnly(); }
		virtual bool CanBeUsedOnAnyThread() const override { return Inner->CanBeUsedOnAnyThread(); }
		virtual bool CanBeUsedOnMultipleThreads() const override { return Inner->CanBeUsedOnMultipleThreads(); }
		virtual bool CanBeUsedOnPanicThread() const override { return Inner->CanBeUsedOnPanicThread(); }

	private:
		FOutputDevice* const Inner;
	};

	/** Synthetic lines with a made-up secret: each must come out without it. */
	bool SelfTest()
	{
		const TArray<FString> Fake = { TEXT("AzosFakeSecret_0123456789") };
		const TCHAR* const Lines[] = {
			TEXT("refreshed token for URL https://api.cesium.com/v1/assets/2/endpoint?access_token=eyJhbGciOi.J9-x_y.zz."),
			TEXT("GET https://tile.googleapis.com/v1/3dtiles/root.json?session=abc&key=AIzaFAKE-key_123 failed"),
			TEXT("{\"type\":\"IMAGERY\",\"accessToken\": \"eyJhbGciOi.J9.zz\",\"url\":\"x\"}"),
			TEXT("Authorization: Bearer eyJhbGciOi.J9.zz"),
			TEXT("the configured value AzosFakeSecret_0123456789 must not show"),
		};
		const TCHAR* const MustGo[] = { TEXT("eyJhbGciOi"), TEXT("AIzaFAKE"), TEXT("AzosFakeSecret") };
		for (const TCHAR* Line : Lines)
		{
			FString Out;
			if (!RedactWith(Line, Fake, Out))
			{
				return false;
			}
			for (const TCHAR* Gone : MustGo)
			{
				if (Out.Contains(Gone, ESearchCase::CaseSensitive))
				{
					return false;
				}
			}
		}
		FString Unused;
		return !RedactWith(TEXT("monkey=1 session=abc an ordinary line"), Fake, Unused);
	}

	void Install()
	{
		if (GLog == nullptr || !Installed.IsEmpty())
		{
			return;
		}
		// The log file and the console window (-log). The debugger channel (OutputDebugString) is
		// left alone: it is not stored and needs a debugger attached.
		for (FOutputDevice* Device : { FPlatformOutputDevices::GetLog(), static_cast<FOutputDevice*>(GLogConsole) })
		{
			if (Device != nullptr && GLog->IsRedirectingTo(Device))
			{
				FOutputDevice* const Filter = new FRedactingOutputDevice(Device);
				GLog->AddOutputDevice(Filter);  // first, so no line is lost in between
				GLog->RemoveOutputDevice(Device);
				Installed.Add({ Device, Filter });
			}
		}
		if (SelfTest())
		{
			UE_LOG(LogAzosIG, Display, TEXT("Log redaction: on for %d log devices (self-test passed)"), Installed.Num());
		}
		else
		{
			UE_LOG(LogAzosIG, Error, TEXT("Log redaction: self-test FAILED; tokens may reach the log"));
		}
	}
}

void AzosLogRedaction::Hide(const FString& Secret)
{
	const FString Value = Secret.TrimStartAndEnd();
	if (Value.Len() < MinSecretChars)
	{
		return;
	}
	{
		FWriteScopeLock Lock(SecretsLock);
		Secrets.AddUnique(Value);
	}
	Install();
}

bool AzosLogRedaction::Redact(const TCHAR* Line, FString& Out)
{
	if (Line == nullptr)
	{
		return false;
	}
	FReadScopeLock Lock(SecretsLock);
	return RedactWith(Line, Secrets, Out);
}

void AzosLogRedaction::Uninstall()
{
	if (GLog == nullptr)
	{
		return;
	}
	for (const FInstalled& I : Installed)
	{
		GLog->AddOutputDevice(I.Original);
		GLog->RemoveOutputDevice(I.Filter);
		// the filter is not deleted: a logging thread may still hold it for one more line
	}
	Installed.Reset();
}
