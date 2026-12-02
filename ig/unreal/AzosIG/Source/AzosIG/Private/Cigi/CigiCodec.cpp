// CIGI 3.3 codec of the AZOS image generator. See CigiCodec.h and docs/icd/cigi-ig.md.
#include "CigiCodec.h"

#include <cstring>

namespace AzosCigi
{
	namespace
	{
		constexpr size_t HeaderBytes = 2;
		constexpr size_t VersionOffset = 2;
		constexpr size_t MagicOffset = 6;
		constexpr uint16_t MagicSwapped = 0x0080;

		inline bool Bit(uint32_t V, unsigned N) { return ((V >> N) & 1u) != 0u; }
		inline uint8_t Bits(uint32_t V, unsigned N, unsigned Width) { return static_cast<uint8_t>((V >> N) & ((1u << Width) - 1u)); }
	}

	const char* StatusText(EStatus Status)
	{
		switch (Status)
		{
		case EStatus::Ok: return "ok";
		case EStatus::End: return "end of message";
		case EStatus::Short: return "message ends inside a packet";
		case EStatus::Size: return "packet size does not match the ICD";
		case EStatus::First: return "wrong first packet";
		case EStatus::Version: return "not CIGI version 3";
		case EStatus::Magic: return "byte-swap magic number is neither 8000h nor 0080h";
		case EStatus::Overflow: return "packet does not fit in the message";
		}
		return "unknown status";
	}

	uint8_t PacketSize(uint8_t Id)
	{
		switch (Id)
		{
		case IdIgCtrl: return SizeIgCtrl;
		case IdEntity: return SizeEntity;
		case IdComponent: return SizeComponent;
		case IdArtPart: return SizeArtPart;
		case IdRate: return SizeRate;
		case IdCelestial: return SizeCelestial;
		case IdAtmos: return SizeAtmos;
		case IdWeather: return SizeWeather;
		case IdViewCtrl: return SizeViewCtrl;
		case IdViewDef: return SizeViewDef;
		case IdHotReq: return SizeHotReq;
		case IdSof: return SizeSof;
		case IdHotResp: return SizeHotResp;
		case IdHotXResp: return SizeHotXResp;
		case IdEvent: return SizeEvent;
		case IdCollSegDef: return SizeCollSegDef;
		case IdCollSegNotif: return SizeCollSegNotif;
		default: return 0;
		}
	}

	float FloatFromWord(uint32_t W)
	{
		float F;
		static_assert(sizeof(F) == sizeof(W), "IEEE-754 single");
		std::memcpy(&F, &W, sizeof(F));
		return F;
	}

	double DoubleFromWords(uint32_t Hi, uint32_t Lo)
	{
		const uint64_t Bits64 = (static_cast<uint64_t>(Hi) << 32) | Lo;
		double D;
		static_assert(sizeof(D) == sizeof(Bits64), "IEEE-754 double");
		std::memcpy(&D, &Bits64, sizeof(D));
		return D;
	}

	// ---- reader -----------------------------------------------------------------------------

	uint64_t FReader::Bytes(size_t At, size_t N) const
	{
		uint64_t V = 0;
		for (size_t I = 0; I < N; ++I)
		{
			const size_t Src = bLittle ? (At + N - 1 - I) : (At + I);
			V = (V << 8) | Msg[Src];
		}
		return V;
	}

	float FReader::F32(size_t At) const { return FloatFromWord(U32(At)); }

	double FReader::F64(size_t At) const
	{
		const uint64_t B = Bytes(At, 8);
		return DoubleFromWords(static_cast<uint32_t>(B >> 32), static_cast<uint32_t>(B & 0xFFFFFFFFu));
	}

	EStatus FReader::Begin(const uint8_t* Message, size_t Length, uint8_t FirstId)
	{
		Msg = Message;
		Len = Length;
		Pos = 0;
		bLittle = false;
		if (Message == nullptr || Length < HeaderBytes)
		{
			return EStatus::Short;
		}
		if (Message[0] != FirstId)
		{
			return EStatus::First;
		}
		const uint8_t Size = PacketSize(FirstId);
		if (Message[1] != Size)
		{
			return EStatus::Size;
		}
		if (Length < Size)
		{
			return EStatus::Short;
		}
		if (Message[VersionOffset] != MajorVersion)
		{
			return EStatus::Version;
		}
		const uint16_t M = static_cast<uint16_t>((Message[MagicOffset] << 8) | Message[MagicOffset + 1]);
		if (M == MagicSwapped)
		{
			bLittle = true;
		}
		else if (M != Magic)
		{
			return EStatus::Magic;
		}
		return EStatus::Ok;
	}

	EStatus FReader::Next(FPacket& Out)
	{
		if (Pos >= Len)
		{
			return EStatus::End;
		}
		if (Len - Pos < HeaderBytes)
		{
			return EStatus::Short;
		}
		const size_t P = Pos;
		const uint8_t Id = Msg[P];
		const uint8_t Size = Msg[P + 1];
		if (Size < HeaderBytes)
		{
			return EStatus::Size;
		}
		if (Len - Pos < Size)
		{
			return EStatus::Short;
		}
		const uint8_t Want = PacketSize(Id);
		if (Want != 0 && Size != Want)
		{
			return EStatus::Size;
		}
		std::memset(&Out, 0, sizeof(Out));
		Out.Id = Id;
		Out.Size = Size;
		Out.Known = Want != 0;
		Pos += Size;
		switch (Id)
		{
		case IdIgCtrl:
		case IdSof:
		{
			const uint8_t F = U8(P + 4);
			if (Id == IdIgCtrl)
			{
				FIgCtrl& C = Out.IgCtrl;
				C.Database = static_cast<int8_t>(U8(P + 3));
				C.Mode = Bits(F, 0, 2);
				C.TimestampValid = Bit(F, 2);
				C.Extrapolation = Bit(F, 3);
				C.Minor = Bits(F, 4, 4);
				C.HostFrame = U32(P + 8);
				C.Timestamp = U32(P + 12);
				C.LastIgFrame = U32(P + 16);
			}
			else
			{
				FSof& S = Out.Sof;
				S.Database = static_cast<int8_t>(U8(P + 3));
				S.Status = U8(P + 4);
				const uint8_t G = U8(P + 5);
				S.Mode = Bits(G, 0, 2);
				S.TimestampValid = Bit(G, 2);
				S.EarthModelHost = Bit(G, 3);
				S.Minor = Bits(G, 4, 4);
				S.IgFrame = U32(P + 8);
				S.Timestamp = U32(P + 12);
				S.LastHostFrame = U32(P + 16);
			}
			break;
		}
		case IdEntity:
		{
			FEntity& E = Out.Entity;
			const uint8_t F = U8(P + 4), G = U8(P + 5);
			E.Id = U16(P + 2);
			E.State = Bits(F, 0, 2);
			E.Attach = Bit(F, 2);
			E.Collision = Bit(F, 3);
			E.InheritAlpha = Bit(F, 4);
			E.Clamp = Bits(F, 5, 2);
			E.AnimDir = Bit(G, 0);
			E.AnimLoop = Bit(G, 1);
			E.AnimState = Bits(G, 2, 2);
			E.Extrapolation = Bit(G, 4);
			E.Alpha = U8(P + 6);
			E.Type = U16(P + 8);
			E.Parent = U16(P + 10);
			E.Roll = F32(P + 12);
			E.Pitch = F32(P + 16);
			E.Yaw = F32(P + 20);
			E.Lat = F64(P + 24);
			E.Lon = F64(P + 32);
			E.Alt = F64(P + 40);
			break;
		}
		case IdComponent:
		{
			FComponent& C = Out.Component;
			C.Id = U16(P + 2);
			C.Instance = U16(P + 4);
			C.Class = Bits(U8(P + 6), 0, 6);
			C.State = U8(P + 7);
			for (size_t I = 0; I < 6; ++I)
			{
				C.Data[I] = U32(P + 8 + 4 * I);
			}
			break;
		}
		case IdArtPart:
		{
			FArtPart& A = Out.ArtPart;
			const uint8_t F = U8(P + 5);
			A.Entity = U16(P + 2);
			A.Part = U8(P + 4);
			A.PartEnable = Bit(F, 0);
			A.XEn = Bit(F, 1);
			A.YEn = Bit(F, 2);
			A.ZEn = Bit(F, 3);
			A.RollEn = Bit(F, 4);
			A.PitchEn = Bit(F, 5);
			A.YawEn = Bit(F, 6);
			A.X = F32(P + 8);
			A.Y = F32(P + 12);
			A.Z = F32(P + 16);
			A.Roll = F32(P + 20);
			A.Pitch = F32(P + 24);
			A.Yaw = F32(P + 28);
			break;
		}
		case IdRate:
		{
			FRate& R = Out.Rate;
			const uint8_t F = U8(P + 5);
			R.Entity = U16(P + 2);
			R.Part = U8(P + 4);
			R.ApplyToPart = Bit(F, 0);
			R.Local = Bit(F, 1);
			R.X = F32(P + 8);
			R.Y = F32(P + 12);
			R.Z = F32(P + 16);
			R.Roll = F32(P + 20);
			R.Pitch = F32(P + 24);
			R.Yaw = F32(P + 28);
			break;
		}
		case IdCelestial:
		{
			FCelestial& C = Out.Celestial;
			const uint8_t F = U8(P + 4);
			C.Hour = U8(P + 2);
			C.Minute = U8(P + 3);
			C.Ephemeris = Bit(F, 0);
			C.Sun = Bit(F, 1);
			C.Moon = Bit(F, 2);
			C.Stars = Bit(F, 3);
			C.DateValid = Bit(F, 4);
			C.Date = U32(P + 8);
			C.StarIntensity = F32(P + 12);
			break;
		}
		case IdAtmos:
		{
			FAtmos& A = Out.Atmos;
			A.Enable = Bit(U8(P + 2), 0);
			A.Humidity = U8(P + 3);
			A.Temp = F32(P + 4);
			A.Visibility = F32(P + 8);
			A.WindH = F32(P + 12);
			A.WindV = F32(P + 16);
			A.WindDir = F32(P + 20);
			A.Pressure = F32(P + 24);
			break;
		}
		case IdWeather:
		{
			FWeather& W = Out.Weather;
			const uint8_t F = U8(P + 6), G = U8(P + 7);
			W.Region = U16(P + 2);
			W.Layer = U8(P + 4);
			W.Humidity = U8(P + 5);
			W.Enable = Bit(F, 0);
			W.Scud = Bit(F, 1);
			W.RandomWinds = Bit(F, 2);
			W.Lightning = Bit(F, 3);
			W.CloudType = Bits(F, 4, 4);
			W.Scope = Bits(G, 0, 2);
			W.Severity = Bits(G, 2, 3);
			float* Fields[] = { &W.Temp, &W.Visibility, &W.ScudFrequency, &W.Coverage, &W.Base, &W.Thickness,
				&W.Transition, &W.WindH, &W.WindV, &W.WindDir, &W.Pressure, &W.Aerosol };
			for (size_t I = 0; I < sizeof(Fields) / sizeof(Fields[0]); ++I)
			{
				*Fields[I] = F32(P + 8 + 4 * I);
			}
			break;
		}
		case IdViewCtrl:
		{
			FViewCtrl& V = Out.ViewCtrl;
			const uint8_t F = U8(P + 5);
			V.View = U16(P + 2);
			V.Group = U8(P + 4);
			V.XEn = Bit(F, 0);
			V.YEn = Bit(F, 1);
			V.ZEn = Bit(F, 2);
			V.RollEn = Bit(F, 3);
			V.PitchEn = Bit(F, 4);
			V.YawEn = Bit(F, 5);
			V.Entity = U16(P + 6);
			V.X = F32(P + 8);
			V.Y = F32(P + 12);
			V.Z = F32(P + 16);
			V.Roll = F32(P + 20);
			V.Pitch = F32(P + 24);
			V.Yaw = F32(P + 28);
			break;
		}
		case IdViewDef:
		{
			FViewDef& V = Out.ViewDef;
			const uint8_t F = U8(P + 5), G = U8(P + 6);
			V.View = U16(P + 2);
			V.Group = U8(P + 4);
			V.NearEn = Bit(F, 0);
			V.FarEn = Bit(F, 1);
			V.LeftEn = Bit(F, 2);
			V.RightEn = Bit(F, 3);
			V.TopEn = Bit(F, 4);
			V.BottomEn = Bit(F, 5);
			V.Mirror = Bits(F, 6, 2);
			V.PixelReplication = Bits(G, 0, 3);
			V.Ortho = Bit(G, 3);
			V.Reorder = Bit(G, 4);
			V.ViewType = Bits(G, 5, 3);
			V.Near = F32(P + 8);
			V.Far = F32(P + 12);
			V.Left = F32(P + 16);
			V.Right = F32(P + 20);
			V.Top = F32(P + 24);
			V.Bottom = F32(P + 28);
			break;
		}
		case IdHotReq:
		{
			FHotReq& H = Out.HotReq;
			const uint8_t F = U8(P + 4);
			H.Id = U16(P + 2);
			H.Type = Bits(F, 0, 2);
			H.Coord = Bits(F, 2, 1);
			H.UpdatePeriod = U8(P + 5);
			H.Entity = U16(P + 6);
			H.Lat = F64(P + 8);
			H.Lon = F64(P + 16);
			H.Alt = F64(P + 24);
			break;
		}
		case IdHotResp:
		{
			FHotResp& H = Out.HotResp;
			const uint8_t F = U8(P + 4);
			H.Id = U16(P + 2);
			H.Valid = Bit(F, 0);
			H.Type = Bits(F, 1, 1);
			H.HostFrameLsn = Bits(F, 4, 4);
			H.Height = F64(P + 8);
			break;
		}
		case IdHotXResp:
		{
			FHotXResp& H = Out.HotXResp;
			const uint8_t F = U8(P + 4);
			H.Id = U16(P + 2);
			H.Valid = Bit(F, 0);
			H.HostFrameLsn = Bits(F, 4, 4);
			H.Hat = F64(P + 8);
			H.Hot = F64(P + 16);
			H.Material = U32(P + 24);
			H.NormalAz = F32(P + 28);
			H.NormalEl = F32(P + 32);
			break;
		}
		case IdEvent:
		{
			FEvent& E = Out.Event;
			E.Id = U16(P + 2);
			for (size_t I = 0; I < EventWords; ++I)
			{
				E.Data[I] = U32(P + 4 + 4 * I);
			}
			break;
		}
		case IdCollSegDef:
		{
			FCollSegDef& C = Out.CollSegDef;
			C.Entity = U16(P + 2);
			C.Segment = U8(P + 4);
			C.Enable = Bit(U8(P + 5), 0);
			C.X1 = F32(P + 8);
			C.Y1 = F32(P + 12);
			C.Z1 = F32(P + 16);
			C.X2 = F32(P + 20);
			C.Y2 = F32(P + 24);
			C.Z2 = F32(P + 28);
			C.MaterialMask = U32(P + 32);
			break;
		}
		case IdCollSegNotif:
		{
			FCollSegNotif& C = Out.CollSegNotif;
			C.Entity = U16(P + 2);
			C.Segment = U8(P + 4);
			C.EntityHit = Bit(U8(P + 5), 0);
			C.Contacted = U16(P + 6);
			C.Material = U32(P + 8);
			C.Distance = F32(P + 12);
			break;
		}
		default:
			break;
		}
		return EStatus::Ok;
	}

	// ---- writer -----------------------------------------------------------------------------

	bool FWriter::Room(size_t N)
	{
		if (Buf == nullptr || Len > Cap || Cap - Len < N)
		{
			bOverflow = true;
			return false;
		}
		return true;
	}

	void FWriter::Bytes(uint64_t V, size_t N)
	{
		for (size_t I = 0; I < N; ++I)
		{
			Buf[Len++] = static_cast<uint8_t>(V >> (8 * (N - 1 - I)));
		}
	}

	void FWriter::F32(float V)
	{
		uint32_t W;
		std::memcpy(&W, &V, sizeof(W));
		U32(W);
	}

	void FWriter::F64(double V)
	{
		uint64_t W;
		std::memcpy(&W, &V, sizeof(W));
		Bytes(W, 8);
	}

	EStatus FWriter::PutSof(const FSof& P)
	{
		if (!Room(SizeSof))
		{
			return EStatus::Overflow;
		}
		U8(IdSof);
		U8(SizeSof);
		U8(MajorVersion);
		U8(static_cast<uint8_t>(P.Database));
		U8(P.Status);
		U8((P.Mode & 3u) | (P.TimestampValid ? 4u : 0u) | (P.EarthModelHost ? 8u : 0u) | ((P.Minor & 15u) << 4));
		U16(Magic);
		U32(P.IgFrame);
		U32(P.Timestamp);
		U32(P.LastHostFrame);
		U32(0); // reserved
		return EStatus::Ok;
	}

	EStatus FWriter::PutHotResp(const FHotResp& P)
	{
		if (!Room(SizeHotResp))
		{
			return EStatus::Overflow;
		}
		U8(IdHotResp);
		U8(SizeHotResp);
		U16(P.Id);
		U8((P.Valid ? 1u : 0u) | ((P.Type & 1u) << 1) | ((P.HostFrameLsn & 15u) << 4));
		Bytes(0, 3); // reserved
		F64(P.Height);
		return EStatus::Ok;
	}

	EStatus FWriter::PutHotXResp(const FHotXResp& P)
	{
		if (!Room(SizeHotXResp))
		{
			return EStatus::Overflow;
		}
		U8(IdHotXResp);
		U8(SizeHotXResp);
		U16(P.Id);
		U8((P.Valid ? 1u : 0u) | ((P.HostFrameLsn & 15u) << 4));
		Bytes(0, 3); // reserved
		F64(P.Hat);
		F64(P.Hot);
		U32(P.Material);
		F32(P.NormalAz);
		F32(P.NormalEl);
		U32(0); // reserved
		return EStatus::Ok;
	}

	EStatus FWriter::PutCollSegNotif(const FCollSegNotif& P)
	{
		if (!Room(SizeCollSegNotif))
		{
			return EStatus::Overflow;
		}
		U8(IdCollSegNotif);
		U8(SizeCollSegNotif);
		U16(P.Entity);
		U8(P.Segment);
		U8(P.EntityHit ? 1u : 0u);
		U16(P.Contacted);
		U32(P.Material);
		F32(P.Distance);
		return EStatus::Ok;
	}

	EStatus FWriter::PutEvent(const FEvent& P)
	{
		if (!Room(SizeEvent))
		{
			return EStatus::Overflow;
		}
		U8(IdEvent);
		U8(SizeEvent);
		U16(P.Id);
		for (size_t I = 0; I < EventWords; ++I)
		{
			U32(P.Data[I]);
		}
		return EStatus::Ok;
	}
}
