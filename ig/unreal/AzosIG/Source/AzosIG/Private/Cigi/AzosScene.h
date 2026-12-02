// What the AZOS-specific components and events of the CIGI link mean (docs/icd/cigi-ig.md, "Solid
// scenery", "Start check", "Crash screen"): the simulation state with the start check, the crash
// text, the hull's collision detection segments and the IG's start check answer.
//
// Plain C++ with no Unreal Engine headers, like the codec: built stand-alone and tested with g++
// against the golden bytes of tools/cigi_golden.py (ig/unreal/tests).
#pragma once

#include "CigiCodec.h"

#include <cstddef>
#include <cstdint>

namespace AzosScene
{
	// Simulation state component (System class, component 2): State
	constexpr uint8_t SimRunning = 0;
	constexpr uint8_t SimPaused = 1;
	constexpr uint8_t SimCrashed = 2;
	// Data 3 flags
	constexpr uint32_t FlagOnGround = 1u;   // the skids are loaded
	constexpr uint32_t FlagCheck = 2u;      // the simulator waits for the start check
	constexpr uint32_t FlagMoved = 4u;      // this start was moved to a clear spot
	constexpr uint32_t FlagSimGround = 8u;  // Data 4 holds the simulator's ground

	struct FSimState
	{
		uint8_t State = SimRunning;
		float Speed = 1.0f;
		uint32_t CheckSerial = 0;   // a new one is a new start check
		bool bOnGround = false;
		bool bCheckPending = false;
		bool bStartMoved = false;
		bool bHaveSimGround = false;
		float SimGroundMslM = 0.0f; // the simulator's ground under the aircraft, m above mean sea level
		float StartMovedM = 0.0f;
	};
	/** The fields of a Simulation state component (an older simulator sends only State and speed:
	 *  no check, no ground). */
	FSimState DecodeSimState(const AzosCigi::FComponent& C);

	// Text components: 24 ASCII characters in the six data words, 4 a word, the first in the high byte
	constexpr int TextChars = 24;
	constexpr int CrashTextParts = 3;
	constexpr uint8_t CrashHit = 1;   // State of a crash text: something was hit (COLLISION)
	constexpr uint8_t CrashOther = 2; // any other crash (CRASHED)
	/** The characters of one text component into Out (TextChars bytes, zero filled after the end);
	 *  characters outside printable ASCII become '?'. Returns the number of characters. */
	int DecodeText(const AzosCigi::FComponent& C, char* Out);

	/** A crash reason put together from its parts (Instance ID 0 .. CrashTextParts - 1). */
	struct FCrashText
	{
		uint8_t Kind = 0; // CrashHit or CrashOther; 0: none received
		char Part[CrashTextParts][TextChars] = {};
		/** Take one part; false for an Instance ID out of range. */
		bool Take(const AzosCigi::FComponent& C);
		/** The whole text into Out (at least CrashTextParts * TextChars + 1 bytes). */
		void Get(char* Out) const;
		void Clear();
	};

	// Materials of the scenery: Material Mask bits of a segment definition, Material Code of a report
	constexpr uint32_t MaterialTerrain = 1u;
	constexpr uint32_t MaterialBuilding = 2u;

	/** One segment of the hull in the ownship's body axes, metres: x forward, y right, z UP (the
	 *  packet's z is down). */
	struct FHullSegment
	{
		bool bEnabled = false;
		double A[3] = {};
		double B[3] = {};
		uint32_t Mask = 0;
	};
	constexpr int MaxHullSegments = 64;
	FHullSegment DecodeHullSegment(const AzosCigi::FCollSegDef& D);

	// Start check answer (Event Notification, event 2)
	constexpr uint16_t EventSpot = 2;
	enum class ESpotResult : uint8_t
	{
		Checking,   // the scenery is loading
		Clear,
		Move,       // not clear: a clear spot is North, East metres away
		NoneFound,  // not clear and no clear spot near
		NotChecked, // the scenery did not load in time
	};
	enum class ESpotWhy : uint8_t
	{
		None,
		Inside, // in or under a building
		Near,   // a building within the rotor disc and its margin
		Uneven, // steep or uneven ground
		Below,  // under the drawn terrain (a start in the air)
	};
	struct FSpotAnswer
	{
		uint32_t Serial = 0;
		ESpotResult Result = ESpotResult::Checking;
		ESpotWhy Why = ESpotWhy::None;
		float NorthM = 0.0f; // true north and east
		float EastM = 0.0f;
	};
	AzosCigi::FEvent EncodeSpot(const FSpotAnswer& A);
	const char* SpotWhyText(ESpotWhy Why);

	/**
	 * Debounce of the hull's contacts: a contact counts when it is seen in Frames frames in a row
	 * with the same kind of surface (a building wins over the terrain in one frame).
	 */
	class FContactFilter
	{
	public:
		explicit FContactFilter(int InFrames = 2) : Frames(InFrames) {}
		/** One frame: Material 0 when nothing is touched. True when the contact is to be reported. */
		bool Step(uint32_t Material);
		void Reset() { Count = 0; Last = 0; }

	private:
		int Frames;
		int Count = 0;
		uint32_t Last = 0;
	};

	/**
	 * Candidate places of the search for a clear start spot: rings round the blocked spot, the
	 * nearest first. Ring k (1 ..) has the radius k x StepM and a place every StepM of its length
	 * (8 at least). Returns false after the last ring (the one of MaxM).
	 */
	bool SearchPlace(int Index, double StepM, double MaxM, double& NorthM, double& EastM);
}
