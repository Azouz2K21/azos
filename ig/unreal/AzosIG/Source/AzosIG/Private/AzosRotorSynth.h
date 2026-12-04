// Procedural helicopter sound: main rotor blade slap at the blade-passing frequency, fenestron
// buzz, turbine whine and broadband rotor noise, from the rotor speed, engine N1 and power the
// host sends (docs/icd/cigi-ig.md, components 5..7). Optional ([AzosIG] ProceduralAudio).
#pragma once

#include "Components/SynthComponent.h"
#include "CoreMinimal.h"

#include <atomic>

#include "AzosRotorSynth.generated.h"

UCLASS(ClassGroup = (AzosIG))
class UAzosRotorSynth : public USynthComponent
{
	GENERATED_BODY()

public:
	UAzosRotorSynth(const FObjectInitializer& ObjectInitializer);

	/** Game thread: the state that drives the sound. Gain 0..1 (distance from the listener). */
	void SetState(float RotorNrPct, float PowerFraction, float EngineN1Pct, bool bEngineRunning, float Gain);

protected:
	virtual bool Init(int32& SampleRate) override;
	virtual int32 OnGenerateAudio(float* OutAudio, int32 NumSamples) override;

private:
	float NextNoise();

	std::atomic<float> Nr { 0.0f };
	std::atomic<float> Power { 0.0f };
	std::atomic<float> N1 { 0.0f };
	std::atomic<float> EngineGain { 0.0f };
	std::atomic<float> OutGain { 0.0f };

	// audio thread state
	float Rate = 48000.0f;
	double BladePhase = 0.0;
	double TailPhase = 0.0;
	double WhinePhase = 0.0;
	float SlapTime = 1.0f;
	float NoiseLp = 0.0f;
	uint32 Seed = 0x1234567u;
};
