// See AzosScene.h and docs/icd/cigi-ig.md.
#include "AzosScene.h"

#include <cmath>
#include <cstring>

namespace AzosScene
{
	namespace
	{
		constexpr double Pi = 3.14159265358979323846;
		constexpr int MinRingPlaces = 8;

		uint32_t WordFromFloat(float F)
		{
			uint32_t W;
			std::memcpy(&W, &F, sizeof(W));
			return W;
		}
	}

	FSimState DecodeSimState(const AzosCigi::FComponent& C)
	{
		FSimState S;
		S.State = C.State <= SimCrashed ? C.State : SimRunning;
		S.Speed = AzosCigi::FloatFromWord(C.Data[0]);
		S.CheckSerial = C.Data[1];
		const uint32_t F = C.Data[2];
		S.bOnGround = (F & FlagOnGround) != 0u;
		S.bCheckPending = (F & FlagCheck) != 0u;
		S.bStartMoved = (F & FlagMoved) != 0u;
		S.bHaveSimGround = (F & FlagSimGround) != 0u;
		S.SimGroundMslM = S.bHaveSimGround ? AzosCigi::FloatFromWord(C.Data[3]) : 0.0f;
		S.StartMovedM = S.bStartMoved ? AzosCigi::FloatFromWord(C.Data[4]) : 0.0f;
		if (!std::isfinite(S.SimGroundMslM))
		{
			S.bHaveSimGround = false;
			S.SimGroundMslM = 0.0f;
		}
		if (!std::isfinite(S.StartMovedM))
		{
			S.StartMovedM = 0.0f;
		}
		return S;
	}

	const char* ApModeName(uint32_t Bit)
	{
		static const char* const Names[ApModes] = { "ALT", "HDG", "SPD", "NAV", "HOVER", "AUTO T/O", "AUTO LAND", "FMS" };
		for (int I = 0; I < ApModes; ++I)
		{
			if (Bit == (1u << I))
			{
				return Names[I];
			}
		}
		return "---";
	}

	FPilotAids DecodePilotAids(const AzosCigi::FComponent& C)
	{
		FPilotAids A;
		const uint32_t F = C.Data[1];
		A.bRequests = C.State != 0 && (F & AidsRequests) != 0u;
		A.bModesValid = (F & AidsFcs) != 0u;
		A.bGuide = (F & AidsGuide) != 0u;
		A.bAdvice = (F & AidsAdvice) != 0u;
		A.bHelp = (F & AidsHelp) != 0u;
		A.bMasterWarning = (F & AidsMasterWarning) != 0u;
		A.bMasterCaution = (F & AidsMasterCaution) != 0u;
		A.Modes = A.bModesValid ? (C.Data[0] & ((1u << ApModes) - 1u)) : 0u;
		return A;
	}

	FEngine DecodeEngine(const AzosCigi::FComponent& C)
	{
		FEngine E;
		E.bRunning = C.State != 0;
		E.N1Pct = AzosCigi::FloatFromWord(C.Data[0]);
		E.TotC = AzosCigi::FloatFromWord(C.Data[1]);
		E.TorquePct = AzosCigi::FloatFromWord(C.Data[2]);
		E.Switch = (C.Data[3] >= 1u && C.Data[3] <= 3u) ? static_cast<int>(C.Data[3]) - 1 : Unknown;
		E.State = (C.Data[4] >= 1u && C.Data[4] <= static_cast<uint32_t>(EngineStates)) ? static_cast<int>(C.Data[4]) - 1 : Unknown;
		return E;
	}

	const char* SwitchName(int Switch)
	{
		static const char* const Names[] = { "OFF", "IDLE", "FLY" };
		return (Switch >= SwitchOff && Switch <= SwitchFly) ? Names[Switch] : "---";
	}

	const char* EngineWord(int State)
	{
		// OFF, CRANK, LIGHTOFF, ACCEL, IDLE, FLY, OEI, RELIGHT, SHUTDOWN, MOTOR, ABORT, FAILED
		static const char* const Words[EngineStates] = { "OFF", "STARTING", "STARTING", "STARTING", "IDLE", "FLY", "FLY (OEI)",
			"RELIGHT", "STOPPING", "ABORTED", "ABORTED", "FAILED" };
		return (State >= 0 && State < EngineStates) ? Words[State] : "---";
	}

	int DecodeText(const AzosCigi::FComponent& C, char* Out)
	{
		int N = 0;
		std::memset(Out, 0, TextChars);
		for (int I = 0; I < TextChars; ++I)
		{
			const char Ch = static_cast<char>((C.Data[I / 4] >> (8 * (3 - I % 4))) & 0xFFu);
			if (Ch == 0)
			{
				break;
			}
			Out[N++] = (Ch >= 32 && Ch < 127) ? Ch : '?';
		}
		return N;
	}

	bool FCrashText::Take(const AzosCigi::FComponent& C)
	{
		if (C.Instance >= CrashTextParts)
		{
			return false;
		}
		Kind = C.State == CrashHit ? CrashHit : CrashOther;
		(void)DecodeText(C, Part[C.Instance]);
		return true;
	}

	void FCrashText::Get(char* Out) const
	{
		int N = 0;
		for (int P = 0; P < CrashTextParts; ++P)
		{
			int K = 0;
			while (K < TextChars && Part[P][K] != 0)
			{
				Out[N++] = Part[P][K++];
			}
			if (K < TextChars)
			{
				break; // the text ended in this part
			}
		}
		Out[N] = 0;
	}

	void FCrashText::Clear()
	{
		Kind = 0;
		std::memset(Part, 0, sizeof(Part));
	}

	FHullSegment DecodeHullSegment(const AzosCigi::FCollSegDef& D)
	{
		FHullSegment S;
		S.bEnabled = D.Enable;
		S.A[0] = D.X1;
		S.A[1] = D.Y1;
		S.A[2] = -static_cast<double>(D.Z1); // the packet's z is down
		S.B[0] = D.X2;
		S.B[1] = D.Y2;
		S.B[2] = -static_cast<double>(D.Z2);
		S.Mask = D.MaterialMask;
		for (int K = 0; K < 3; ++K)
		{
			if (!std::isfinite(S.A[K]) || !std::isfinite(S.B[K]))
			{
				S.bEnabled = false;
			}
		}
		return S;
	}

	AzosCigi::FEvent EncodeSpot(const FSpotAnswer& A)
	{
		AzosCigi::FEvent E {};
		E.Id = EventSpot;
		E.Data[0] = (A.Serial & 0xFFFFu) | (static_cast<uint32_t>(A.Result) << 16) | (static_cast<uint32_t>(A.Why) << 24);
		E.Data[1] = WordFromFloat(A.NorthM);
		E.Data[2] = WordFromFloat(A.EastM);
		return E;
	}

	const char* SpotWhyText(ESpotWhy Why)
	{
		switch (Why)
		{
		case ESpotWhy::Inside: return "in or under a building";
		case ESpotWhy::Near: return "a building within the rotor disc";
		case ESpotWhy::Uneven: return "steep or uneven ground";
		case ESpotWhy::Below: return "under the terrain";
		default: return "not clear";
		}
	}

	bool FContactFilter::Step(uint32_t Material)
	{
		if (Material == 0u)
		{
			Reset();
			return false;
		}
		Count = (Material == Last) ? Count + 1 : 1;
		Last = Material;
		return Count >= Frames;
	}

	bool SearchPlace(int Index, double StepM, double MaxM, double& NorthM, double& EastM)
	{
		if (Index < 0 || StepM <= 0.0)
		{
			return false;
		}
		for (int Ring = 1; Ring * StepM <= MaxM + 1.0e-9; ++Ring)
		{
			const double R = Ring * StepM;
			int Places = static_cast<int>(std::ceil(2.0 * Pi * R / StepM));
			Places = Places < MinRingPlaces ? MinRingPlaces : Places;
			if (Index < Places)
			{
				// start to the north and go round by the east; odd rings half a place on
				const double Ang = 2.0 * Pi * (Index + 0.5 * (Ring % 2)) / Places;
				NorthM = R * std::cos(Ang);
				EastM = R * std::sin(Ang);
				return true;
			}
			Index -= Places;
		}
		return false;
	}

	FObstacleShape DecodeObstacleShape(const AzosCigi::FComponent& C)
	{
		FObstacleShape S;
		S.HalfLengthM = AzosCigi::FloatFromWord(C.Data[0]);
		S.HalfWidthM = AzosCigi::FloatFromWord(C.Data[1]);
		S.HeightM = AzosCigi::FloatFromWord(C.Data[2]);
		S.bGrounded = (C.Data[3] & ObstacleGrounded) != 0u;
		S.bHidden = (C.Data[3] & ObstacleHidden) != 0u;
		S.Number = static_cast<uint16_t>(C.Data[4] & 0xFFFFu);
		S.Group = static_cast<uint16_t>(C.Data[4] >> 16);
		S.Shape = C.State < static_cast<uint8_t>(EObstacleShape::Count) ? static_cast<EObstacleShape>(C.State) : EObstacleShape::Block;
		S.bValid = C.State < static_cast<uint8_t>(EObstacleShape::Count) && std::isfinite(S.HalfLengthM) && std::isfinite(S.HalfWidthM) &&
			std::isfinite(S.HeightM) && S.HalfLengthM > 0.0f && S.HalfWidthM > 0.0f && S.HeightM > 0.0f;
		return S;
	}

	FObstacleSet DecodeObstacleSet(const AzosCigi::FComponent& C)
	{
		FObstacleSet S;
		S.Revision = C.Data[0];
		S.Count = C.Data[1];
		S.Proximity = static_cast<uint16_t>(C.Data[2] & 0xFFFFu);
		S.Hit = static_cast<uint16_t>(C.Data[3] & 0xFFFFu);
		S.bDestination = (C.Data[4] & SetDestination) != 0u;
		return S;
	}

	int ObstacleSlot(uint16_t EntityId)
	{
		return (EntityId >= ObstacleEntityBase && EntityId < ObstacleEntityBase + MaxObstacles) ? static_cast<int>(EntityId - ObstacleEntityBase) : -1;
	}

	FRoute DecodeRoute(const AzosCigi::FComponent& C)
	{
		FRoute R;
		R.bOn = C.State == 1u;
		R.RefLatDeg = AzosCigi::DoubleFromWords(C.Data[0], C.Data[1]);
		R.RefLonDeg = AzosCigi::DoubleFromWords(C.Data[2], C.Data[3]);
		R.Serial = C.Data[4];
		R.Count = static_cast<int>(C.Data[5] & 0xFFu);
		R.Active = static_cast<int>((C.Data[5] >> 8) & 0xFFu);
		const uint32_t State = (C.Data[5] >> 16) & 0xFFu;
		R.PathState = State <= static_cast<uint32_t>(EPathState::Hold) ? static_cast<EPathState>(State) : EPathState::Off;
		R.Flags = C.Data[5] >> 24;
		if (R.Count > MaxRoutePoints || !std::isfinite(R.RefLatDeg) || !std::isfinite(R.RefLonDeg) || std::fabs(R.RefLatDeg) > 90.0)
		{
			R.bOn = false;
		}
		if (!R.bOn)
		{
			R.Count = 0;
		}
		return R;
	}

	FRoutePoint DecodeRoutePoint(const AzosCigi::FComponent& C)
	{
		FRoutePoint P;
		P.Index = C.Instance;
		P.DLatDeg = AzosCigi::FloatFromWord(C.Data[0]);
		P.DLonDeg = AzosCigi::FloatFromWord(C.Data[1]);
		P.AltMslM = AzosCigi::FloatFromWord(C.Data[2]);
		P.TurnRadiusM = AzosCigi::FloatFromWord(C.Data[3]);
		P.Type = static_cast<uint8_t>(C.Data[4] & 0xFFu);
		P.PlanFlags = static_cast<uint8_t>((C.Data[4] >> 8) & 0xFFu);
		P.Waypoint = static_cast<uint8_t>((C.Data[4] >> 16) & 0xFFu);
		P.Serial = C.Data[5];
		P.bValid = C.Instance < MaxRoutePoints && std::isfinite(P.DLatDeg) && std::isfinite(P.DLonDeg) && std::isfinite(P.AltMslM) &&
			std::isfinite(P.TurnRadiusM) && P.TurnRadiusM >= 0.0f;
		return P;
	}

	FVisionCamera DecodeVisionCamera(const AzosCigi::FComponent& C)
	{
		FVisionCamera V;
		V.bOn = C.State == 1u;
		V.XM = AzosCigi::FloatFromWord(C.Data[0]);
		V.YM = AzosCigi::FloatFromWord(C.Data[1]);
		V.ZM = AzosCigi::FloatFromWord(C.Data[2]);
		V.PitchDeg = AzosCigi::FloatFromWord(C.Data[3]);
		V.FocalPx = AzosCigi::FloatFromWord(C.Data[4]);
		V.Width = static_cast<int>(C.Data[5] & 0xFFFu);
		V.Height = static_cast<int>((C.Data[5] >> 12) & 0xFFFu);
		V.Fps = static_cast<int>(C.Data[5] >> 24);
		V.bValid = std::isfinite(V.XM) && std::isfinite(V.YM) && std::isfinite(V.ZM) && std::isfinite(V.PitchDeg) &&
			std::isfinite(V.FocalPx) && V.FocalPx > 0.0f && V.Width > 0 && V.Height > 0;
		return V;
	}

	FVisionReport DecodeVisionReport(const AzosCigi::FComponent& C)
	{
		FVisionReport R;
		R.bUnitOn = (C.Data[0] & VisUnitOn) != 0u;
		R.bReport = (C.Data[0] & VisReport) != 0u && C.State == 1u;
		R.bCamerasOn = (C.Data[0] & VisCameras) != 0u;
		if (R.bReport)
		{
			R.Status = C.Data[1];
			R.Count = static_cast<int>(C.Data[2] <= static_cast<uint32_t>(MaxSensed) ? C.Data[2] : static_cast<uint32_t>(MaxSensed));
			R.Counter = C.Data[3];
			R.Frame = C.Data[4];
			R.AgeMs = C.Data[5];
		}
		return R;
	}

	const char* VisionStatusText(uint32_t Status)
	{
		if ((Status & VisStValid) != 0u)
		{
			return "";
		}
		if ((Status & (VisStCamL | VisStCamR)) != (VisStCamL | VisStCamR))
		{
			return "CAMERA FAULT";
		}
		if ((Status & VisStAlign) == 0u)
		{
			return "NOT ALIGNED";
		}
		if ((Status & VisStNav) == 0u)
		{
			return "NO NAVIGATION";
		}
		if ((Status & VisStPace) == 0u)
		{
			return "SLOW";
		}
		return "NOT VALID";
	}

	FSensedBox DecodeSensedBox(const AzosCigi::FComponent& C)
	{
		FSensedBox B;
		B.HalfLengthM = AzosCigi::FloatFromWord(C.Data[0]);
		B.HalfWidthM = AzosCigi::FloatFromWord(C.Data[1]);
		B.HeightM = AzosCigi::FloatFromWord(C.Data[2]);
		B.bOpen = (C.State & SensedOpen) != 0u;
		B.bNew = (C.State & SensedNew) != 0u;
		B.Id = static_cast<uint8_t>(C.Data[3] & 0xFFu);
		B.ConfPct = static_cast<uint8_t>((C.Data[3] >> 8) & 0xFFu);
		B.Age = static_cast<uint8_t>((C.Data[3] >> 16) & 0xFFu);
		B.Frame = C.Data[4];
		B.bValid = std::isfinite(B.HalfLengthM) && std::isfinite(B.HalfWidthM) && std::isfinite(B.HeightM) && B.HalfLengthM > 0.0f &&
			B.HalfWidthM > 0.0f && B.HeightM > 0.0f;
		return B;
	}

	int SensedSlot(uint16_t EntityId)
	{
		return (EntityId >= SensedEntityBase && EntityId < SensedEntityBase + MaxSensed) ? static_cast<int>(EntityId - SensedEntityBase) : -1;
	}

	namespace
	{
		bool IsRound(const FObstacleShape& S) { return S.Shape == EObstacleShape::Cylinder; }
	}

	bool InsideObstacle(const FObstacleShape& S, const double P[3], double Margin)
	{
		if (P[2] < -Margin || P[2] > S.HeightM + Margin)
		{
			return false;
		}
		if (IsRound(S))
		{
			const double R = S.HalfLengthM + Margin;
			return P[0] * P[0] + P[1] * P[1] <= R * R;
		}
		return std::fabs(P[0]) <= S.HalfLengthM + Margin && std::fabs(P[1]) <= S.HalfWidthM + Margin;
	}

	double SegmentEntry(const FObstacleShape& S, const double A[3], const double B[3], double Margin)
	{
		if (InsideObstacle(S, A, Margin))
		{
			return 0.0;
		}
		const double D[3] = { B[0] - A[0], B[1] - A[1], B[2] - A[2] };
		double T0 = 0.0;
		double T1 = 1.0;
		// the slab of the height, then the box's two slabs or the cylinder's circle
		auto Slab = [&](double Origin, double Dir, double Lo, double Hi) -> bool
		{
			if (std::fabs(Dir) < 1.0e-12)
			{
				return Origin >= Lo && Origin <= Hi;
			}
			double Ta = (Lo - Origin) / Dir;
			double Tb = (Hi - Origin) / Dir;
			if (Ta > Tb)
			{
				const double T = Ta;
				Ta = Tb;
				Tb = T;
			}
			T0 = Ta > T0 ? Ta : T0;
			T1 = Tb < T1 ? Tb : T1;
			return T0 <= T1;
		};
		if (!Slab(A[2], D[2], -Margin, S.HeightM + Margin))
		{
			return -1.0;
		}
		if (IsRound(S))
		{
			const double R = S.HalfLengthM + Margin;
			const double Qa = D[0] * D[0] + D[1] * D[1];
			const double Qb = 2.0 * (A[0] * D[0] + A[1] * D[1]);
			const double Qc = A[0] * A[0] + A[1] * A[1] - R * R;
			if (Qa < 1.0e-12)
			{
				return Qc <= 0.0 ? T0 : -1.0;
			}
			const double Disc = Qb * Qb - 4.0 * Qa * Qc;
			if (Disc < 0.0)
			{
				return -1.0;
			}
			const double Sq = std::sqrt(Disc);
			const double Ta = (-Qb - Sq) / (2.0 * Qa);
			const double Tb = (-Qb + Sq) / (2.0 * Qa);
			T0 = Ta > T0 ? Ta : T0;
			T1 = Tb < T1 ? Tb : T1;
			return T0 <= T1 ? T0 : -1.0;
		}
		if (!Slab(A[0], D[0], -S.HalfLengthM - Margin, S.HalfLengthM + Margin) || !Slab(A[1], D[1], -S.HalfWidthM - Margin, S.HalfWidthM + Margin))
		{
			return -1.0;
		}
		return T0;
	}
}
