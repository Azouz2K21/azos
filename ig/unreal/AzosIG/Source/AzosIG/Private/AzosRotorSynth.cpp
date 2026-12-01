// Procedural helicopter sound. See AzosRotorSynth.h.
#include "AzosRotorSynth.h"

#include "AzosIG.h"

namespace
{
	constexpr int32 SampleRateHz = 48000;
	constexpr double BladesMain = 4.0;
	constexpr double BladesTail = 10.0;           // fenestron fan blades
	constexpr double SlapDecayS = 0.012;          // blade slap envelope
	constexpr double SlapToneHz = 95.0;           // body of the slap
	constexpr double WhineHzPerPct = 32.0;        // turbine whine: 3.2 kHz at 100 % N1
	constexpr float NoiseLowPass = 0.08f;         // one-pole coefficient of the broadband noise
	constexpr float MasterGain = 0.35f;
}

UAzosRotorSynth::UAzosRotorSynth(const FObjectInitializer& ObjectInitializer)
	: Super(ObjectInitializer)
{
	bAutoActivate = false;
}

void UAzosRotorSynth::SetState(float RotorNrPct, float PowerFraction, float EngineN1Pct, bool bEngineRunning, float Gain)
{
	Nr.store(FMath::Max(0.0f, RotorNrPct) / 100.0f);
	Power.store(FMath::Clamp(PowerFraction, 0.0f, 1.5f));
	N1.store(FMath::Max(0.0f, EngineN1Pct));
	EngineGain.store(bEngineRunning ? 1.0f : 0.0f);
	OutGain.store(FMath::Clamp(Gain, 0.0f, 1.0f));
}

bool UAzosRotorSynth::Init(int32& SampleRate)
{
	SampleRate = SampleRateHz;
	Rate = static_cast<float>(SampleRateHz);
	NumChannels = 1;
	return true;
}

float UAzosRotorSynth::NextNoise()
{
	Seed ^= Seed << 13;
	Seed ^= Seed >> 17;
	Seed ^= Seed << 5;
	return static_cast<float>(Seed) / 2147483648.0f - 1.0f;
}

int32 UAzosRotorSynth::OnGenerateAudio(float* OutAudio, int32 NumSamples)
{
	const float NrNow = Nr.load();
	const float PowerNow = Power.load();
	const float N1Now = N1.load();
	const float Eng = EngineGain.load();
	const float Gain = OutGain.load() * MasterGain;
	const double Omega = AzosIG::RotorNominalRadS * NrNow;               // rad/s
	const double BladeHz = BladesMain * Omega / (2.0 * PI);              // 26 Hz at 100 %
	const double TailHz = BladesTail * Omega * AzosIG::TrGearRatio / (2.0 * PI);
	const double WhineHz = WhineHzPerPct * N1Now;
	const float SlapAmp = FMath::Clamp(NrNow, 0.0f, 1.2f) * (0.45f + 0.55f * PowerNow);
	const float TailAmp = 0.08f * FMath::Clamp(NrNow, 0.0f, 1.2f);
	const float WhineAmp = 0.05f * Eng * FMath::Clamp(N1Now / 100.0f, 0.0f, 1.1f);
	const float NoiseAmp = 0.15f * FMath::Clamp(NrNow, 0.0f, 1.2f) * (0.5f + 0.5f * PowerNow);
	const float Dt = 1.0f / Rate;
	for (int32 I = 0; I < NumSamples; ++I)
	{
		BladePhase += BladeHz * Dt;
		if (BladePhase >= 1.0)
		{
			BladePhase -= 1.0;
			SlapTime = 0.0f;
		}
		SlapTime += Dt;
		const float Env = FMath::Exp(-SlapTime / static_cast<float>(SlapDecayS));
		const float N = NextNoise();
		NoiseLp += NoiseLowPass * (N - NoiseLp);
		const float Slap = Env * (0.7f * FMath::Sin(2.0f * PI * static_cast<float>(SlapToneHz) * SlapTime) + 0.3f * N);
		TailPhase = FMath::Fmod(TailPhase + TailHz * Dt, 1.0);
		WhinePhase = FMath::Fmod(WhinePhase + WhineHz * Dt, 1.0);
		const float Tail = FMath::Sin(2.0f * PI * static_cast<float>(TailPhase));
		const float Whine = FMath::Sin(2.0f * PI * static_cast<float>(WhinePhase)) + 0.3f * FMath::Sin(4.0f * PI * static_cast<float>(WhinePhase));
		OutAudio[I] = Gain * (SlapAmp * Slap + TailAmp * Tail + WhineAmp * Whine + NoiseAmp * NoiseLp * 4.0f);
	}
	return NumSamples;
}
