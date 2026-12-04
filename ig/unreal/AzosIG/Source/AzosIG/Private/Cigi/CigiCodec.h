// CIGI 3.3 codec of the AZOS image generator (docs/icd/cigi-ig.md).
//
// Plain C++ with no Unreal Engine headers, written from the CIGI 3.3 ICD (it shares no code with
// the simulator's sim/cigi.c), so that it builds stand-alone and is tested with g++ against the
// golden bytes of tools/cigi_golden.py (ig/unreal/tests). Every field is read and written byte by
// byte; the decoder accepts big- and little-endian senders (byte-swap magic number in the first
// packet), the encoder writes big-endian.
#pragma once

#include <cstddef>
#include <cstdint>

namespace AzosCigi
{
	enum class EStatus : uint8_t
	{
		Ok,
		End,      // no more packets
		Short,    // the message ends inside a packet
		Size,     // a packet size below the header or not the ICD size of a known packet
		First,    // the first packet is not the one the direction requires
		Version,  // not CIGI major version 3
		Magic,    // byte-swap magic number is neither 8000h nor 0080h
		Overflow, // the packet does not fit in the writer's buffer
	};

	const char* StatusText(EStatus Status);

	// Packet identifiers and sizes (bytes) of the subset.
	constexpr uint8_t IdIgCtrl = 1, SizeIgCtrl = 24;
	constexpr uint8_t IdEntity = 2, SizeEntity = 48;
	constexpr uint8_t IdComponent = 4, SizeComponent = 32;
	constexpr uint8_t IdArtPart = 6, SizeArtPart = 32;
	constexpr uint8_t IdRate = 8, SizeRate = 32;
	constexpr uint8_t IdCelestial = 9, SizeCelestial = 16;
	constexpr uint8_t IdAtmos = 10, SizeAtmos = 32;
	constexpr uint8_t IdWeather = 12, SizeWeather = 56;
	constexpr uint8_t IdViewCtrl = 16, SizeViewCtrl = 32;
	constexpr uint8_t IdViewDef = 21, SizeViewDef = 32;
	constexpr uint8_t IdCollSegDef = 22, SizeCollSegDef = 40;
	constexpr uint8_t IdHotReq = 24, SizeHotReq = 32;
	constexpr uint8_t IdSof = 101, SizeSof = 24;
	constexpr uint8_t IdHotResp = 102, SizeHotResp = 16;
	constexpr uint8_t IdHotXResp = 103, SizeHotXResp = 40;
	constexpr uint8_t IdCollSegNotif = 113, SizeCollSegNotif = 16;
	constexpr uint8_t IdEvent = 116, SizeEvent = 16;
	constexpr size_t EventWords = 3;

	constexpr uint8_t MajorVersion = 3;
	constexpr uint8_t MinorVersion = 3;
	constexpr uint16_t Magic = 0x8000;
	constexpr double SecondsPerTick = 10.0e-6;

	/** ICD size of a packet of the subset, 0 for other packets. */
	uint8_t PacketSize(uint8_t Id);

	struct FIgCtrl
	{
		int8_t Database;
		uint8_t Mode;
		bool TimestampValid, Extrapolation;
		uint8_t Minor;
		uint32_t HostFrame, Timestamp, LastIgFrame;
	};
	struct FEntity
	{
		uint16_t Id;
		uint8_t State;
		bool Attach, Collision, InheritAlpha;
		uint8_t Clamp;
		bool AnimDir, AnimLoop;
		uint8_t AnimState;
		bool Extrapolation;
		uint8_t Alpha;
		uint16_t Type, Parent;
		float Roll, Pitch, Yaw;
		double Lat, Lon, Alt;
	};
	struct FComponent
	{
		uint16_t Id, Instance;
		uint8_t Class, State;
		uint32_t Data[6];
	};
	struct FArtPart
	{
		uint16_t Entity;
		uint8_t Part;
		bool PartEnable, XEn, YEn, ZEn, RollEn, PitchEn, YawEn;
		float X, Y, Z, Roll, Pitch, Yaw;
	};
	struct FRate
	{
		uint16_t Entity;
		uint8_t Part;
		bool ApplyToPart, Local;
		float X, Y, Z, Roll, Pitch, Yaw;
	};
	struct FCelestial
	{
		uint8_t Hour, Minute;
		bool Ephemeris, Sun, Moon, Stars, DateValid;
		uint32_t Date; // MMDDYYYY
		float StarIntensity;
	};
	struct FAtmos
	{
		bool Enable;
		uint8_t Humidity;
		float Temp, Visibility, WindH, WindV, WindDir, Pressure;
	};
	struct FWeather
	{
		uint16_t Region;
		uint8_t Layer, Humidity;
		bool Enable, Scud, RandomWinds, Lightning;
		uint8_t CloudType, Scope, Severity;
		float Temp, Visibility, ScudFrequency, Coverage, Base, Thickness, Transition, WindH, WindV, WindDir, Pressure, Aerosol;
	};
	struct FViewCtrl
	{
		uint16_t View;
		uint8_t Group;
		bool XEn, YEn, ZEn, RollEn, PitchEn, YawEn;
		uint16_t Entity;
		float X, Y, Z, Roll, Pitch, Yaw;
	};
	struct FViewDef
	{
		uint16_t View;
		uint8_t Group;
		bool NearEn, FarEn, LeftEn, RightEn, TopEn, BottomEn;
		uint8_t Mirror, PixelReplication;
		bool Ortho, Reorder;
		uint8_t ViewType;
		float Near, Far, Left, Right, Top, Bottom;
	};
	struct FHotReq
	{
		uint16_t Id;
		uint8_t Type;  // 0 HAT, 1 HOT, 2 extended
		uint8_t Coord; // 0 geodetic, 1 entity
		uint8_t UpdatePeriod;
		uint16_t Entity;
		double Lat, Lon, Alt;
	};
	struct FSof
	{
		int8_t Database;
		uint8_t Status, Mode;
		bool TimestampValid, EarthModelHost;
		uint8_t Minor;
		uint32_t IgFrame, Timestamp, LastHostFrame;
	};
	struct FHotResp
	{
		uint16_t Id;
		bool Valid;
		uint8_t Type; // 0 HAT, 1 HOT
		uint8_t HostFrameLsn;
		double Height;
	};
	struct FHotXResp
	{
		uint16_t Id;
		bool Valid;
		uint8_t HostFrameLsn;
		double Hat, Hot;
		uint32_t Material;
		float NormalAz, NormalEl;
	};

	/** Collision Detection Segment Definition (host to IG): a line on an entity, in its body axes
	 *  (x forward, y right, z down, m), that the IG tests against its scenery. */
	struct FCollSegDef
	{
		uint16_t Entity;
		uint8_t Segment;
		bool Enable;
		float X1, Y1, Z1, X2, Y2, Z2;
		uint32_t MaterialMask;
	};
	/** Collision Detection Segment Notification (IG to host): a segment touches something. */
	struct FCollSegNotif
	{
		uint16_t Entity;
		uint8_t Segment;
		bool EntityHit;      // Collision Type: false = non-entity (the scenery)
		uint16_t Contacted;  // Contacted Entity ID (when EntityHit)
		uint32_t Material;   // Material Code of the surface touched
		float Distance;      // Intersection Distance from the segment's start, m
	};

	/** Event Notification (IG to host): the AZOS IG state, event 1 (docs/icd/cigi-ig.md). */
	struct FEvent
	{
		uint16_t Id;
		uint32_t Data[EventWords];
	};

	struct FPacket
	{
		uint8_t Id;
		uint8_t Size;
		bool Known; // in the subset (the union holds it); other packets are skipped by size
		union
		{
			FIgCtrl IgCtrl;
			FEntity Entity;
			FComponent Component;
			FArtPart ArtPart;
			FRate Rate;
			FCelestial Celestial;
			FAtmos Atmos;
			FWeather Weather;
			FViewCtrl ViewCtrl;
			FViewDef ViewDef;
			FHotReq HotReq;
			FCollSegDef CollSegDef;
			FCollSegNotif CollSegNotif;
			FSof Sof;
			FHotResp HotResp;
			FHotXResp HotXResp;
			FEvent Event;
		};
	};

	/** Reads one message packet by packet. */
	class FReader
	{
	public:
		/** Check the first packet (FirstId, version, magic) and the byte order. */
		EStatus Begin(const uint8_t* Message, size_t Length, uint8_t FirstId);
		/** Next packet; End after the last one. */
		EStatus Next(FPacket& Out);
		bool IsLittleEndian() const { return bLittle; }

	private:
		uint64_t Bytes(size_t At, size_t N) const;
		uint8_t U8(size_t At) const { return Msg[At]; }
		uint16_t U16(size_t At) const { return static_cast<uint16_t>(Bytes(At, 2)); }
		uint32_t U32(size_t At) const { return static_cast<uint32_t>(Bytes(At, 4)); }
		float F32(size_t At) const;
		double F64(size_t At) const;

		const uint8_t* Msg = nullptr;
		size_t Len = 0;
		size_t Pos = 0;
		bool bLittle = false;
	};

	/** Writes packets big-endian into a caller's buffer; a packet that does not fit is not written. */
	class FWriter
	{
	public:
		FWriter(uint8_t* Buffer, size_t Capacity) : Buf(Buffer), Cap(Capacity) {}
		EStatus PutSof(const FSof& P);
		EStatus PutHotResp(const FHotResp& P);
		EStatus PutHotXResp(const FHotXResp& P);
		EStatus PutEvent(const FEvent& P);
		EStatus PutCollSegNotif(const FCollSegNotif& P);
		size_t Length() const { return Len; }
		bool Overflowed() const { return bOverflow; }

	private:
		bool Room(size_t N);
		void Bytes(uint64_t V, size_t N);
		void U8(uint32_t V) { Bytes(V, 1); }
		void U16(uint32_t V) { Bytes(V, 2); }
		void U32(uint32_t V) { Bytes(V, 4); }
		void F32(float V);
		void F64(double V);

		uint8_t* Buf;
		size_t Cap;
		size_t Len = 0;
		bool bOverflow = false;
	};

	/** IEEE-754 bit patterns of component data words. */
	float FloatFromWord(uint32_t W);
	double DoubleFromWords(uint32_t Hi, uint32_t Lo);
}
