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
	constexpr double HostHoldS = 1.0;             // another host is taken only after the current one is silent this long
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

FString FAzosCigiLink::GetIgnoredHostText() const
{
	const bool bLately = IgnoredAddr.IsValid() && (FPlatformTime::Seconds() - IgnoredTime) < 2.0 * HostHoldS;
	return bLately ? IgnoredAddr->ToString(true) : FString();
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

int32 FAzosCigiLink::Poll(FAzosHostState& State, TArray<FAzosHotAsk>& HotRequests)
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
	TArray<FAzosHotAsk>& HotRequests)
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
	const double Now = FPlatformTime::Seconds();
	if (HostAddr.IsValid() && !(*HostAddr == From) && (Now - LastMessageTime) < HostHoldS)
	{
		// one host at a time: two simulators never interleave in the picture
		IgnoredAddr = From.Clone();
		IgnoredTime = Now;
		Report(EFail::OtherHost, FString::Printf(TEXT("host %s ignored: %s feeds this IG"), *From.ToString(true), *HostAddr->ToString(true)));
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

void FAzosCigiLink::Apply(const AzosCigi::FPacket& P, FAzosHostState& S, TArray<FAzosHotAsk>& HotRequests, double Now)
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
		else if (AzosScene::ObstacleSlot(P.Entity.Id) >= 0)
		{
			FAzosHostState::FObstacleSlot& O = S.Obstacles[AzosScene::ObstacleSlot(P.Entity.Id)];
			O.bActive = P.Entity.State == AzosScene::EntityActive;
			O.Entity = P.Entity;
			if (!O.bActive)
			{
				O.bHaveShape = false;
			}
		}
		else if (P.Entity.Id == AzosScene::DestinationEntity)
		{
			S.bHaveDest = P.Entity.State == AzosScene::EntityActive;
			S.Dest = P.Entity;
		}
		else if (AzosScene::SensedSlot(P.Entity.Id) >= 0)
		{
			FAzosHostState::FSensedSlot& O = S.Sensed[AzosScene::SensedSlot(P.Entity.Id)];
			O.bActive = P.Entity.State == AzosScene::EntityActive;
			O.Entity = P.Entity;
			if (!O.bActive)
			{
				O.bHaveBox = false;
			}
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
				const AzosScene::FEngine Eng = AzosScene::DecodeEngine(C);
				S.bEngineRunning[E] = Eng.bRunning;
				S.EngineN1[E] = Eng.N1Pct;
				S.EngineSwitch[E] = Eng.Switch;
				S.EngineState[E] = Eng.State;
			}
			else if (C.Id == CompRotor)
			{
				S.bRotorTurning = C.State != 0;
				S.RotorNrPct = AzosCigi::FloatFromWord(C.Data[0]);
				S.RotorThrustN = AzosCigi::FloatFromWord(C.Data[1]);
				S.RotorPowerW = AzosCigi::FloatFromWord(C.Data[2]);
				S.RotorConingDeg = AzosCigi::FloatFromWord(C.Data[4]);
				S.RotorRatedW = AzosCigi::FloatFromWord(C.Data[5]);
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
			S.SimPid = C.State != 0 ? C.Data[1] : 0u;
		}
		else if (C.Class == ClassSystem && C.Id == CompSysState)
		{
			S.SimState = C.State <= static_cast<uint8>(ESimState::Crashed) ? static_cast<ESimState>(C.State) : ESimState::Running;
			S.SimSpeed = AzosCigi::FloatFromWord(C.Data[0]);
			S.Sim = AzosScene::DecodeSimState(C);
			S.bHaveSim = true;
		}
		else if (C.Class == ClassSystem && C.Id == CompSysCrashText)
		{
			(void)S.Crash.Take(C);
		}
		else if (C.Class == ClassEntity && C.Id == AzosScene::CompObstacleShape && AzosScene::ObstacleSlot(C.Instance) >= 0)
		{
			FAzosHostState::FObstacleSlot& O = S.Obstacles[AzosScene::ObstacleSlot(C.Instance)];
			O.Shape = AzosScene::DecodeObstacleShape(C);
			O.bHaveShape = true;
		}
		else if (C.Class == ClassSystem && C.Id == AzosScene::CompObstacleSet)
		{
			S.ObstSet = AzosScene::DecodeObstacleSet(C);
			S.bHaveObstSet = true;
			S.ObstSetTime = Now;
		}
		else if (C.Class == ClassSystem && C.Id == AzosScene::CompRoute)
		{
			S.Route = AzosScene::DecodeRoute(C);
			S.bHaveRoute = true;
			S.RouteTime = Now;
		}
		else if (C.Class == ClassSystem && C.Id == AzosScene::CompRoutePoint)
		{
			const AzosScene::FRoutePoint Pt = AzosScene::DecodeRoutePoint(C);
			if (Pt.bValid)
			{
				S.RoutePoints[Pt.Index] = Pt;
			}
		}
		else if (C.Class == ClassSystem && C.Id == AzosScene::CompVisionReport)
		{
			S.VisionReport = AzosScene::DecodeVisionReport(C);
			S.bHaveVisionReport = true;
			S.VisionReportTime = Now;
		}
		else if (C.Class == ClassView && C.Instance == AzosScene::VisionViewId && C.Id == AzosScene::CompVisionCamera)
		{
			S.VisionCamera = AzosScene::DecodeVisionCamera(C);
			S.bHaveVisionCamera = S.VisionCamera.bValid;
		}
		else if (C.Class == ClassView && C.Instance == AzosScene::VisionViewId && C.Id == AzosScene::CompVisionPresses)
		{
			S.VisionPresses = C.Data[0];
			S.bHaveVisionPresses = true;
		}
		else if (C.Class == ClassEntity && C.Id == AzosScene::CompSensedBox && AzosScene::SensedSlot(C.Instance) >= 0)
		{
			FAzosHostState::FSensedSlot& O = S.Sensed[AzosScene::SensedSlot(C.Instance)];
			O.Box = AzosScene::DecodeSensedBox(C);
			O.bHaveBox = O.Box.bValid;
		}
		else if (C.Class == ClassSystem && C.Id == AzosScene::CompPilotAids)
		{
			S.Aids = AzosScene::DecodePilotAids(C);
			S.bHaveAids = true;
		}
		else if (C.Class == ClassView && C.Id == CompViewMode)
		{
			if (C.State < static_cast<uint8>(EView::Count))
			{
				// a new view, or the same view commanded again (the host's serial, Data 6)
				const EView V = static_cast<EView>(C.State);
				if (!S.bHaveViewMode || V != S.View || C.Data[5] != S.HostViewSerial)
				{
					S.View = V;
					++S.ViewModeSerial;
				}
				S.HostViewSerial = C.Data[5];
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
		else if (C.Class == ClassView && C.Id == CompViewLook)
		{
			S.bLook = C.State != 0;
			S.LookX = FMath::Clamp(AzosCigi::FloatFromWord(C.Data[0]), -1.0f, 1.0f);
			S.LookY = FMath::Clamp(AzosCigi::FloatFromWord(C.Data[1]), -1.0f, 1.0f);
			S.LookRateDegS = AzosCigi::FloatFromWord(C.Data[2]);
		}
		else if (C.Class == ClassSystem && C.Id == CompSysMenu)
		{
			for (int32 K = 0; K < MenuLeft; ++K)
			{
				S.MenuCount[K] = C.Data[K];
			}
			S.MenuCount[MenuLeft] = C.Data[5] & 0xFFFFu;
			S.MenuCount[MenuRight] = C.Data[5] >> 16;
			S.bHaveMenuInput = true;
		}
		else if (C.Class == ClassSystem && C.Id == CompSysAural)
		{
			S.AuralKind = C.State <= static_cast<uint8>(EAural::Caution) ? static_cast<EAural>(C.State) : EAural::None;
			S.AuralSerial = C.Data[0];
			S.AuralMessage = C.Data[1];
			S.bAuralWarningOn = C.Data[2] != 0;
			S.bAuralIgPlays = C.Data[3] != 0;
			S.bHaveAural = true;
		}
		else if (C.Class == ClassSystem && C.Id == CompSysAuralText)
		{
			// 4 ASCII characters a word, the first in the high byte; ends at the first zero
			constexpr int32 Chars = 6 * 4;
			ANSICHAR Text[Chars + 1] = {};
			int32 N = 0;
			for (int32 I = 0; I < Chars; ++I)
			{
				const ANSICHAR Ch = static_cast<ANSICHAR>((C.Data[I / 4] >> (8 * (3 - I % 4))) & 0xFFu);
				if (Ch == 0)
				{
					break;
				}
				Text[N++] = (Ch >= 32 && Ch < 127) ? Ch : '?';
			}
			S.AuralText = ANSI_TO_TCHAR(Text);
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
		HotRequests.Add({ P.HotReq, LastHostFrame });
		break;
	case AzosCigi::IdCollSegDef:
		if (P.CollSegDef.Entity == OwnshipId && P.CollSegDef.Segment < AzosScene::MaxHullSegments)
		{
			S.Hull[P.CollSegDef.Segment] = AzosScene::DecodeHullSegment(P.CollSegDef);
			S.HullCount = FMath::Max(S.HullCount, static_cast<int32>(P.CollSegDef.Segment) + 1);
		}
		break;
	default:
		break; // IG-to-host packets from the host are ignored
	}
}

void FAzosCigiLink::SendFrame(uint32 IgFrame, const TArray<AzosCigi::FHotResp>& Responses, const AzosCigi::FEvent& State,
	const AzosCigi::FEvent& Spot, const AzosCigi::FCollSegNotif* Contact)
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
	(void)W.PutEvent(State); // before the answers: these always fit
	(void)W.PutEvent(Spot);
	if (Contact != nullptr)
	{
		(void)W.PutCollSegNotif(*Contact);
	}
	for (const AzosCigi::FHotResp& R : Responses)
	{
		AzosCigi::FHotResp Out = R;
		Out.HostFrameLsn = static_cast<uint8>(R.HostFrameLsn & HostFrameLsnMask);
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
