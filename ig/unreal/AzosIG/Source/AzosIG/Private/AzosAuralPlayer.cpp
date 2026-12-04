// CAS aural alerts in the image generator. See AzosAuralPlayer.h.
#include "AzosAuralPlayer.h"

#include "Components/AudioComponent.h"
#include "Engine/World.h"
#include "HttpModule.h"
#include "Interfaces/IHttpRequest.h"
#include "Interfaces/IHttpResponse.h"
#include "Kismet/GameplayStatics.h"
#include "Sound/SoundWaveProcedural.h"

namespace
{
	const TCHAR* const ToneWarning = TEXT("tone-warning");
	const TCHAR* const ToneCaution = TEXT("tone-caution");
	constexpr double GapS = 0.15;          // between the attention sound and the voice
	constexpr double WaitForClipS = 1.5;   // a clip still loading is skipped after this
	constexpr double RetryS = 10.0;        // a clip that failed to load is asked for again after this
	constexpr int32 MaxClipBytes = 4 * 1024 * 1024;
	constexpr int32 MaxQueue = 8;
	constexpr int32 PcmBits = 16;

	uint32 Le32(const TArray<uint8>& B, int32 At)
	{
		return static_cast<uint32>(B[At]) | (static_cast<uint32>(B[At + 1]) << 8) | (static_cast<uint32>(B[At + 2]) << 16) |
			(static_cast<uint32>(B[At + 3]) << 24);
	}
	uint16 Le16(const TArray<uint8>& B, int32 At)
	{
		return static_cast<uint16>(B[At] | (B[At + 1] << 8));
	}
}

FString UAzosAuralPlayer::ClipName(const FString& Text)
{
	FString Out;
	bool bDash = false;
	for (const TCHAR C : Text)
	{
		if (FChar::IsAlnum(C) && C < 128)
		{
			if (bDash && !Out.IsEmpty())
			{
				Out.AppendChar(TEXT('-'));
			}
			bDash = false;
			Out.AppendChar(FChar::ToLower(C));
		}
		else
		{
			bDash = true;
		}
	}
	return Out;
}

bool UAzosAuralPlayer::ParseWav(const TArray<uint8>& Wav, TArray<uint8>& Pcm, int32& Rate)
{
	// RIFF / WAVE, PCM 16-bit mono: "fmt " and "data" chunks
	if (Wav.Num() < 12 || FMemory::Memcmp(Wav.GetData(), "RIFF", 4) != 0 || FMemory::Memcmp(Wav.GetData() + 8, "WAVE", 4) != 0)
	{
		return false;
	}
	bool bFormat = false;
	int32 At = 12;
	while (At + 8 <= Wav.Num())
	{
		const uint32 Size = Le32(Wav, At + 4);
		const int32 Body = At + 8;
		if (Size > static_cast<uint32>(Wav.Num() - Body))
		{
			return false;
		}
		if (FMemory::Memcmp(Wav.GetData() + At, "fmt ", 4) == 0 && Size >= 16)
		{
			const uint16 Format = Le16(Wav, Body);
			const uint16 Channels = Le16(Wav, Body + 2);
			Rate = static_cast<int32>(Le32(Wav, Body + 4));
			const uint16 Bits = Le16(Wav, Body + 14);
			bFormat = Format == 1 && Channels == 1 && Bits == PcmBits && Rate > 0;
			if (!bFormat)
			{
				return false;
			}
		}
		else if (FMemory::Memcmp(Wav.GetData() + At, "data", 4) == 0 && bFormat)
		{
			Pcm.Reset();
			Pcm.Append(Wav.GetData() + Body, static_cast<int32>(Size) & ~1);
			return Pcm.Num() > 0;
		}
		At = Body + static_cast<int32>(Size) + static_cast<int32>(Size & 1u);
	}
	return false;
}

void UAzosAuralPlayer::Play(AzosIG::EAural Kind, const FString& Text)
{
	if (Kind == AzosIG::EAural::None || Queue.Num() >= MaxQueue)
	{
		return;
	}
	Queue.Add(Kind == AzosIG::EAural::Warning ? ToneWarning : ToneCaution);
	const FString Voice = ClipName(Text);
	if (!Voice.IsEmpty())
	{
		Queue.Add(Voice);
	}
}

void UAzosAuralPlayer::Stop()
{
	Queue.Reset();
	for (UAudioComponent* A : Playing)
	{
		if (IsValid(A))
		{
			A->Stop();
		}
	}
	Playing.Reset();
}

void UAzosAuralPlayer::Fetch(const FString& Name, const FString& HostIp, int32 HttpPort, double Now)
{
	FClip& C = Clips.FindOrAdd(Name);
	if (C.IsReady() || C.bPending || (C.bFailed && Now < C.RetryAt))
	{
		return;
	}
	C.bPending = true;
	C.bFailed = false;
	const TSharedRef<IHttpRequest, ESPMode::ThreadSafe> R = FHttpModule::Get().CreateRequest();
	R->SetURL(FString::Printf(TEXT("http://%s:%d/aural/%s.wav"), *HostIp, HttpPort, *Name)); // the ground station's clips
	R->SetVerb(TEXT("GET"));
	TWeakObjectPtr<UAzosAuralPlayer> Self(this);
	const FString Key = Name;
	const FString From = Host;
	R->OnProcessRequestComplete().BindLambda([Self, Key, From](FHttpRequestPtr, FHttpResponsePtr Resp, bool bOk)
	{
		if (!Self.IsValid() || Self->Host != From)
		{
			return; // another simulator meanwhile
		}
		FClip& Clip = Self->Clips.FindOrAdd(Key);
		Clip.bPending = false;
		const bool bGot = bOk && Resp.IsValid() && Resp->GetResponseCode() == 200 && Resp->GetContent().Num() <= MaxClipBytes &&
			ParseWav(Resp->GetContent(), Clip.Pcm, Clip.Rate);
		if (!bGot)
		{
			Clip.bFailed = true;
			Clip.RetryAt = FPlatformTime::Seconds() + RetryS;
			Clip.Pcm.Reset();
			Clip.Rate = 0;
			UE_LOG(LogAzosIG, Warning, TEXT("Aural alert: no clip aural/%s.wav from the simulator (HTTP %d)"), *Key,
				Resp.IsValid() ? Resp->GetResponseCode() : 0);
		}
		else
		{
			UE_LOG(LogAzosIG, Display, TEXT("Aural alert: clip aural/%s.wav loaded, %.2f s at %d Hz"), *Key,
				static_cast<double>(Clip.Pcm.Num() / 2) / Clip.Rate, Clip.Rate);
		}
	});
	R->ProcessRequest();
}

double UAzosAuralPlayer::PlayClip(UWorld* World, const FClip& Clip, float Volume)
{
	USoundWaveProcedural* Wave = NewObject<USoundWaveProcedural>(this);
	const double Seconds = static_cast<double>(Clip.Pcm.Num() / 2) / Clip.Rate;
	Wave->SetSampleRate(static_cast<uint32>(Clip.Rate));
	Wave->NumChannels = 1;
	Wave->Duration = static_cast<float>(Seconds);
	Wave->SoundGroup = SOUNDGROUP_Default;
	Wave->bLooping = false;
	Wave->QueueAudio(Clip.Pcm.GetData(), Clip.Pcm.Num());
	if (UAudioComponent* A = UGameplayStatics::SpawnSound2D(World, Wave, Volume))
	{
		Playing.Add(A);
	}
	++Played;
	return Seconds;
}

void UAzosAuralPlayer::Tick(UWorld* World, double Now, const FString& HostIp, int32 HttpPort, float Volume)
{
	const FString Me = FString::Printf(TEXT("%s:%d"), *HostIp, HttpPort);
	if (Me != Host)
	{
		Host = Me; // another simulator (or none): its own clips
		Clips.Reset();
	}
	if (HostIp.IsEmpty() || HttpPort <= 0 || World == nullptr)
	{
		Stop();
		return;
	}
	Fetch(ToneWarning, HostIp, HttpPort, Now);
	Fetch(ToneCaution, HostIp, HttpPort, Now);
	for (const FString& Name : Queue)
	{
		Fetch(Name, HostIp, HttpPort, Now);
	}
	// a finished clip's component is stopped (procedural sounds play silence after their data)
	for (int32 I = Playing.Num() - 1; I >= 0; --I)
	{
		if (!IsValid(Playing[I]) || Now >= NextAt)
		{
			if (IsValid(Playing[I]))
			{
				Playing[I]->Stop();
			}
			Playing.RemoveAt(I);
		}
	}
	if (Queue.IsEmpty() || Now < NextAt)
	{
		QueuedAt = Now;
		return;
	}
	const FClip* C = Clips.Find(Queue[0]);
	if (C != nullptr && C->IsReady())
	{
		NextAt = Now + PlayClip(World, *C, Volume) + GapS;
		Queue.RemoveAt(0);
		QueuedAt = Now;
	}
	else if ((C != nullptr && C->bFailed) || Now - QueuedAt > WaitForClipS)
	{
		Queue.RemoveAt(0); // not there: the next one
		QueuedAt = Now;
	}
}
