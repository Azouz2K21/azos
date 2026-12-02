// The CAS aural alerts in the image generator (H135 Helionix style): a warning is the attention tone
// then the voice, a caution the single chime then the voice. The simulator decides what to say and
// when (sim/aural.c: a warning repeats until acknowledged, a caution sounds once) and which player
// says it (the IG when it is connected with its sound on, else the ground station's aural.js), so
// an alert is heard exactly once. The clips are the ground station's WAV files
// (groundstation/aural/*.wav, tools/gen_aural.py), fetched from the simulator's web server and kept.
#pragma once

#include "AzosIG.h"
#include "CoreMinimal.h"
#include "UObject/Object.h"

#include "AzosAuralPlayer.generated.h"

class UAudioComponent;

UCLASS()
class UAzosAuralPlayer : public UObject
{
	GENERATED_BODY()

public:
	/** Queue an alert: its attention sound, then its voice (the clip named after Text). */
	void Play(AzosIG::EAural Kind, const FString& Text);
	/** Fetch what is missing and play what is due. Host = the simulator's address and HTTP port. */
	void Tick(UWorld* World, double Now, const FString& HostIp, int32 HttpPort, float Volume);
	/** Silence (sound off, the simulator gone). */
	void Stop();
	/** The clip name of a CAS text: "ENG 1 FAIL" -> "eng-1-fail" (as sim/aural.c aural_clip_name). */
	static FString ClipName(const FString& Text);
	int32 GetPlayed() const { return Played; }

private:
	struct FClip
	{
		TArray<uint8> Pcm; // 16-bit mono
		int32 Rate = 0;
		bool bPending = false;
		bool bFailed = false;
		double RetryAt = 0.0;
		bool IsReady() const { return Rate > 0 && Pcm.Num() > 0; }
	};
	void Fetch(const FString& Name, const FString& HostIp, int32 HttpPort, double Now);
	static bool ParseWav(const TArray<uint8>& Wav, TArray<uint8>& Pcm, int32& Rate);
	double PlayClip(UWorld* World, const FClip& Clip, float Volume);

	TMap<FString, FClip> Clips;
	TArray<FString> Queue;       // clip names still to play, in order
	double NextAt = 0.0;         // when the next clip may start
	double QueuedAt = 0.0;       // when the head of the queue became due (a clip still loading waits)
	FString Host;                // whose clips these are
	int32 Played = 0;

	UPROPERTY()
	TArray<UAudioComponent*> Playing;
};
