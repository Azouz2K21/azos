// UDP side of the image generator. See AzosCigiLink.h and docs/icd/cigi-ig.md.
#include "AzosCigiLink.h"

#include "Common/UdpSocketBuilder.h"
#include "HAL/PlatformTime.h"
#include "IPAddress.h"
#include "Interfaces/IPv4/IPv4Address.h"
#include "SocketSubsystem.h"
#include "Sockets.h"

namespace
{
	constexpr int32 RxBufferBytes = 2048;         // a host message is at most 1400 bytes
	constexpr int32 TxBufferBytes = 1400;         // Start of Frame + HAT/HOT responses
	constexpr int32 SocketBufferBytes = 1 << 18;  // OS receive buffer
	constexpr int32 MaxDatagramsPerPoll = 256;
	constexpr uint32 ReportEvery = 600;           // repeated failures: first and every 600th
	constexpr double RateWindowS = 1.0;
	constexpr uint8 HostFrameLsnMask = 0x0F;
}

FAzosCigiLink::~FAzosCigiLink()
{
	Close();
}

bool FAzosCigiLink::Open(int32 Port)
{
	Close();
	if (Port <= 0 || Port > 65535)
	{
		UE_LOG(LogAzosIG, Error, TEXT("CIGI: bad UDP port %d (want 1..65535)"), Port);
		return false;
	}
	Socket = FUdpSocketBuilder(TEXT("AzosIG CIGI"))
				 .AsNonBlocking()
				 .AsReusable()
				 .BoundToAddress(FIPv4Address::Any)
				 .BoundToPort(static_cast<uint16>(Port))
				 .WithReceiveBufferSize(SocketBufferBytes)
				 .WithSendBufferSize(SocketBufferBytes)
				 .Build();
	if (Socket == nullptr)
	{
		UE_LOG(LogAzosIG, Error, TEXT("CIGI: cannot open UDP port %d (in use or not allowed)"), Port);
		return false;
	}
	BoundPort = Port;
	RxBuffer.SetNumZeroed(RxBufferBytes);
	TxBuffer.SetNumZeroed(TxBufferBytes);
	FMemory::Memzero(FailCount, sizeof(FailCount));
	UE_LOG(LogAzosIG, Display, TEXT("CIGI 3.3: listening for the host on UDP port %d"), Port);
	return true;
}

void FAzosCigiLink::Close()
{
	if (Socket != nullptr)
	{
		Socket->Close();
		ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM)->DestroySocket(Socket);
		Socket = nullptr;
		UE_LOG(LogAzosIG, Display, TEXT("CIGI: UDP port %d closed (%llu host messages)"), BoundPort, MessagesIn);
	}
	HostAddr.Reset();
}

FString FAzosCigiLink::GetHostText() const
{
	return HostAddr.IsValid() ? HostAddr->ToString(true) : FString(TEXT("-"));
}

FString FAzosCigiLink::GetHostIp() const
{
	return HostAddr.IsValid() ? HostAddr->ToString(false) : FString();
}

void FAzosCigiLink::Report(EFail Kind, const FString& Text)
{
	const uint32 N = ++FailCount[static_cast<int32>(Kind)];
	++ErrorCount;
	if (N == 1 || (N % ReportEvery) == 0)
	{
		UE_LOG(LogAzosIG, Warning, TEXT("CIGI: %s (%u times)"), *Text, N);
	}
}

int32 FAzosCigiLink::Poll(FAzosHostState& State, TArray<AzosCigi::FHotReq>& HotRequests)
{
	if (Socket == nullptr)
	{
		return 0;
	}
	ISocketSubsystem* Sockets = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM);
	TSharedRef<FInternetAddr> From = Sockets->CreateInternetAddr();
	const uint64 Before = MessagesIn;
	for (int32 I = 0; I < MaxDatagramsPerPoll; ++I)
	{
		int32 Read = 0;
		if (!Socket->RecvFrom(RxBuffer.GetData(), RxBuffer.Num(), Read, *From))
		{
			const ESocketErrors E = Sockets->GetLastErrorCode();
			if (E == SE_EWOULDBLOCK || E == SE_NO_ERROR)
			{
				break;
			}
			if (E == SE_EMSGSIZE)
			{
				Report(EFail::TooLarge, FString::Printf(TEXT("message from the host larger than %d bytes dropped"), RxBufferBytes));
				continue;
			}
			if (E == SE_ECONNRESET)
			{
				// Windows reports an ICMP port unreachable from an earlier send here.
				Report(EFail::Send, FString::Printf(TEXT("the host at %s does not listen for answers (port unreachable)"), *GetHostText()));
				continue;
			}
			Report(EFail::Receive, FString::Printf(TEXT("receive failed (%s)"), Sockets->GetSocketError(E)));
			break;
		}
		if (Read <= 0)
		{
			break;
		}
		Handle(RxBuffer.GetData(), Read, *From, State, HotRequests);
	}
	const double Now = FPlatformTime::Seconds();
	RateWindowCount += static_cast<uint32>(MessagesIn - Before);
	if (Now - RateWindowStart >= RateWindowS)
	{
		HostRate = RateWindowStart > 0.0 ? RateWindowCount / (Now - RateWindowStart) : 0.0;
		RateWindowStart = Now;
		RateWindowCount = 0;
	}
	return static_cast<int32>(MessagesIn - Before);
}

void FAzosCigiLink::Handle(const uint8* Data, int32 Length, const FInternetAddr& From, FAzosHostState& State,
	TArray<AzosCigi::FHotReq>& HotRequests)
{
	AzosCigi::FReader Reader;
	const AzosCigi::EStatus Begin = Reader.Begin(Data, static_cast<size_t>(Length), AzosCigi::IdIgCtrl);
	if (Begin == AzosCigi::EStatus::First)
	{
		Report(EFail::NotIgControl, FString::Printf(TEXT("message from %s does not start with IG Control (packet %u)"),
										*From.ToString(true), Data[0]));
		return;
	}
	if (Begin != AzosCigi::EStatus::Ok)
	{
		Report(EFail::BadMessage, FString::Printf(TEXT("malformed message from %s (%s, %d bytes)"), *From.ToString(true),
									  ANSI_TO_TCHAR(AzosCigi::StatusText(Begin)), Length));
		return;
	}
	if (!HostAddr.IsValid() || !(*HostAddr == From))
	{
		if (HostAddr.IsValid())
		{
			Report(EFail::HostChanged, FString::Printf(TEXT("host moved from %s to %s"), *HostAddr->ToString(true), *From.ToString(true)));
		}
		else
		{
			UE_LOG(LogAzosIG, Display, TEXT("CIGI: host at %s (%s)"), *From.ToString(true),
				Reader.IsLittleEndian() ? TEXT("little-endian") : TEXT("big-endian"));
		}
		HostAddr = From.Clone();
	}
	const double Now = FPlatformTime::Seconds();
	AzosCigi::FPacket P;
	AzosCigi::EStatus St;
	while ((St = Reader.Next(P)) == AzosCigi::EStatus::Ok)
	{
		if (P.Known)
		{
			Apply(P, State, HotRequests, Now);
		}
	}
	if (St != AzosCigi::EStatus::End)
	{
		Report(EFail::BadPacket, FString::Printf(TEXT("malformed packet in a message from the host (%s)"), ANSI_TO_TCHAR(AzosCigi::StatusText(St))));
	}
	++MessagesIn;
	LastMessageTime = Now;
	State.FrameTime = Now;
}

void FAzosCigiLink::Apply(const AzosCigi::FPacket& P, FAzosHostState& S, TArray<AzosCigi::FHotReq>& HotRequests, double Now)
{
	using namespace AzosIG;
	switch (P.Id)
	{
	case AzosCigi::IdIgCtrl:
		S.HostFrame = P.IgCtrl.HostFrame;
		S.Timestamp = P.IgCtrl.Timestamp;
		LastHostFrame = P.IgCtrl.HostFrame;
		break;
	case AzosCigi::IdEntity:
		if (P.Entity.Id == OwnshipId)
		{
			S.Entity = P.Entity;
			S.EntityTime = Now;
			S.bHaveEntity = true;
		}
		break;
	case AzosCigi::IdRate:
		if (P.Rate.Entity != OwnshipId)
		{
			break;
		}
		if (!P.Rate.ApplyToPart)
		{
			S.Rate = P.Rate;
		}
		else if (P.Rate.Part == PartMrHub)
		{
			S.MainRotorRateDegS = P.Rate.Yaw;
		}
		else if (P.Rate.Part == PartTrHub)
		{
			S.TailRotorRateDegS = P.Rate.Yaw;
		}
		break;
	case AzosCigi::IdArtPart:
		if (P.ArtPart.Entity == OwnshipId && P.ArtPart.Part < PartCount)
		{
			S.Part[P.ArtPart.Part] = P.ArtPart;
			S.bHavePart[P.ArtPart.Part] = P.ArtPart.PartEnable;
			S.PartTime = Now;
		}
		break;
	case AzosCigi::IdComponent:
	{
		const AzosCigi::FComponent& C = P.Component;
		if (C.Class == ClassEntity && C.Instance == OwnshipId)
		{
			if (C.Id >= CompNavLights && C.Id <= CompSearchlight)
			{
				S.bLight[C.Id] = C.State != 0;
			}
			else if (C.Id == CompEngine1 || C.Id == CompEngine2)
			{
				const int32 E = C.Id - CompEngine1;
				S.bEngineRunning[E] = C.State != 0;
				S.EngineN1[E] = AzosCigi::FloatFromWord(C.Data[0]);
			}
			else if (C.Id == CompRotor)
			{
				S.bRotorTurning = C.State != 0;
				S.RotorNrPct = AzosCigi::FloatFromWord(C.Data[0]);
				S.RotorThrustN = AzosCigi::FloatFromWord(C.Data[1]);
				S.RotorPowerW = AzosCigi::FloatFromWord(C.Data[2]);
				S.RotorConingDeg = AzosCigi::FloatFromWord(C.Data[4]);
			}
		}
		else if (C.Class == ClassSystem && C.Id == CompSysOrigin)
		{
			S.OriginLat = AzosCigi::DoubleFromWords(C.Data[0], C.Data[1]);
			S.OriginLon = AzosCigi::DoubleFromWords(C.Data[2], C.Data[3]);
			S.OriginElevM = AzosCigi::FloatFromWord(C.Data[4]);
			S.GeoidM = AzosCigi::FloatFromWord(C.Data[5]);
			S.bGeoidKnown = C.State == 1;
			S.bHaveOrigin = true;
		}
		else if (C.Class == ClassSystem && C.Id == CompSysWeb)
		{
			S.HttpPort = C.State != 0 && C.Data[0] > 0 && C.Data[0] <= MAX_uint16 ? static_cast<int32>(C.Data[0]) : 0;
		}
		else if (C.Class == ClassSystem && C.Id == CompSysState)
		{
			S.SimState = C.State <= static_cast<uint8>(ESimState::Crashed) ? static_cast<ESimState>(C.State) : ESimState::Running;
			S.SimSpeed = AzosCigi::FloatFromWord(C.Data[0]);
		}
		else if (C.Class == ClassView && C.Id == CompViewMode)
		{
			if (C.State < static_cast<uint8>(EView::Count))
			{
				const EView V = static_cast<EView>(C.State);
				if (!S.bHaveViewMode || V != S.View)
				{
					S.View = V;
					++S.ViewModeSerial;
				}
				S.bHaveViewMode = true;
			}
			S.TowerLat = AzosCigi::DoubleFromWords(C.Data[0], C.Data[1]);
			S.TowerLon = AzosCigi::DoubleFromWords(C.Data[2], C.Data[3]);
			S.TowerMslM = AzosCigi::FloatFromWord(C.Data[4]);
		}
		else if (C.Class == ClassView && C.Id == CompViewGlance)
		{
			S.bHaveGlance = C.State != 0;
			S.GlanceCount = C.Data[0];
			S.GlanceYawDeg = AzosCigi::FloatFromWord(C.Data[1]);
			S.GlancePitchDeg = AzosCigi::FloatFromWord(C.Data[2]);
			S.GlanceFovDeg = AzosCigi::FloatFromWord(C.Data[3]);
			S.GlanceTimeS = AzosCigi::FloatFromWord(C.Data[4]);
			S.GlanceHoldS = AzosCigi::FloatFromWord(C.Data[5]);
		}
		break;
	}
	case AzosCigi::IdCelestial:
		S.Celestial = P.Celestial;
		S.bHaveCelestial = true;
		++S.EnvSerial;
		break;
	case AzosCigi::IdAtmos:
		S.Atmos = P.Atmos;
		S.bHaveAtmos = true;
		++S.EnvSerial;
		break;
	case AzosCigi::IdWeather:
		if (P.Weather.Layer == LayerCloud1)
		{
			S.Cloud = P.Weather;
			S.bHaveCloud = true;
		}
		else if (P.Weather.Layer == LayerRain)
		{
			S.Rain = P.Weather;
			S.bHaveRain = true;
		}
		++S.EnvSerial;
		break;
	case AzosCigi::IdViewDef:
		S.ViewDef = P.ViewDef;
		S.bHaveViewDef = true;
		break;
	case AzosCigi::IdViewCtrl:
		S.ViewCtrl = P.ViewCtrl;
		S.bHaveViewCtrl = true;
		break;
	case AzosCigi::IdHotReq:
		HotRequests.Add(P.HotReq);
		break;
	default:
		break; // IG-to-host packets from the host are ignored
	}
}

void FAzosCigiLink::SendFrame(uint32 IgFrame, const TArray<AzosCigi::FHotResp>& Responses)
{
	if (Socket == nullptr || !HostAddr.IsValid())
	{
		return;
	}
	AzosCigi::FWriter W(TxBuffer.GetData(), static_cast<size_t>(TxBuffer.Num()));
	AzosCigi::FSof Sof {};
	Sof.Database = 0;
	Sof.Status = 0;
	Sof.Mode = 1; // operate
	Sof.TimestampValid = true;
	Sof.EarthModelHost = false;
	Sof.Minor = AzosCigi::MinorVersion;
	Sof.IgFrame = IgFrame;
	Sof.Timestamp = static_cast<uint32>(FPlatformTime::Seconds() / AzosCigi::SecondsPerTick);
	Sof.LastHostFrame = LastHostFrame;
	(void)W.PutSof(Sof);
	for (const AzosCigi::FHotResp& R : Responses)
	{
		AzosCigi::FHotResp Out = R;
		Out.HostFrameLsn = static_cast<uint8>(LastHostFrame & HostFrameLsnMask);
		if (W.PutHotResp(Out) != AzosCigi::EStatus::Ok)
		{
			break; // the rest go in the next frame's answers
		}
	}
	int32 Sent = 0;
	if (!Socket->SendTo(TxBuffer.GetData(), static_cast<int32>(W.Length()), Sent, *HostAddr) || Sent != static_cast<int32>(W.Length()))
	{
		ISocketSubsystem* Sockets = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM);
		Report(EFail::Send, FString::Printf(TEXT("send to %s failed (%s)"), *GetHostText(), Sockets->GetSocketError(Sockets->GetLastErrorCode())));
		return;
	}
	++MessagesOut;
}
