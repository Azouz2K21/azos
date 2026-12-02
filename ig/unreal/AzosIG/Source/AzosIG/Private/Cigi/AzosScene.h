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

	// Pilot aids (System class, component 8; docs/icd/cigi-ig.md "Pilot aids"): Data 2 flags
	constexpr uint16_t CompPilotAids = 8;
	constexpr uint32_t AidsRequests = 1u; // the simulator takes the menu's requests 9-21
	constexpr uint32_t AidsFcs = 2u;      // Data 1 holds the flight computers' engaged modes
	constexpr uint32_t AidsGuide = 4u;    // the pilot guidance is there (help card, advice)
	constexpr uint32_t AidsAdvice = 8u;   // its advice is on
	constexpr uint32_t AidsHelp = 16u;    // the help card is shown
	constexpr uint32_t AidsMasterWarning = 32u; // the cockpit's MASTER WARNING lamp is lit (flashed by the IG)
	constexpr uint32_t AidsMasterCaution = 64u; // the MASTER CAUTION lamp is lit
	// Data 1: the flight computers' autopilot mode bits (AP_* of apps/fcs/include/fcs_types.h)
	constexpr int ApModes = 8;
	constexpr uint32_t ApAlt = 1u;
	constexpr uint32_t ApHdg = 2u;
	constexpr uint32_t ApSpd = 4u;
	constexpr uint32_t ApNav = 8u;
	constexpr uint32_t ApHover = 16u;
	constexpr uint32_t ApAutoTo = 32u;
	constexpr uint32_t ApAutoLand = 64u;
	constexpr uint32_t ApFms = 128u;
	/** The name of an autopilot mode bit as the PFD's mode annunciator shows it ("ALT" .. "FMS"). */
	const char* ApModeName(uint32_t Bit);
	struct FPilotAids
	{
		bool bRequests = false;   // the menu's engine, autopilot, help and advice rows work
		bool bModesValid = false; // Modes is the flight computers' (else not known)
		bool bGuide = false;
		bool bAdvice = false;
		bool bHelp = false;
		bool bMasterWarning = false; // the panel's master lamps (an older simulator: dark)
		bool bMasterCaution = false;
		uint32_t Modes = 0;
	};
	FPilotAids DecodePilotAids(const AzosCigi::FComponent& C);

	// Engine components (Entity class, components 5 and 6): Data 4 the engine control switch + 1,
	// Data 5 the engine control state + 1 (0: not given)
	constexpr int Unknown = -1;
	constexpr int SwitchOff = 0;
	constexpr int SwitchIdle = 1;
	constexpr int SwitchFly = 2;
	constexpr int EngineStates = 12; // fcs_eng_state_t: OFF .. FAILED
	struct FEngine
	{
		bool bRunning = false;
		float N1Pct = 0.0f;
		float TotC = 0.0f;
		float TorquePct = 0.0f;
		int Switch = Unknown; // SwitchOff, SwitchIdle, SwitchFly
		int State = Unknown;  // fcs_eng_state_t
	};
	FEngine DecodeEngine(const AzosCigi::FComponent& C);
	/** The switch position: "OFF", "IDLE", "FLY" ("---" when not known). */
	const char* SwitchName(int Switch);
	/** The engine control state in the pilot's words, as the ground station's displays say it
	 *  (engineWord in groundstation/js/engines.js): OFF, STARTING, IDLE, FLY, FLY (OEI), RELIGHT,
	 *  STOPPING, ABORTED, FAILED ("---" when not known). */
	const char* EngineWord(int State);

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

	// Obstacles (docs/icd/cigi-ig.md "Obstacles"): one entity each, the shape and sizes in an entity
	// component of it; the set's revision, the proximity alert and the obstacle hit in a System
	// component; the mission destination as one more entity
	constexpr int MaxObstacles = 32;                 // HAL_OBST_MAX
	constexpr uint16_t ObstacleEntityBase = 1000;    // obstacle slot k is entity 1000 + k
	constexpr uint16_t DestinationEntity = 1100;
	constexpr uint16_t ObstacleTypeBase = 200;       // Entity Type = 200 + shape
	constexpr uint16_t DestinationType = 210;
	constexpr uint16_t CompObstacleShape = 20;       // Entity class, Instance ID = the obstacle's entity
	constexpr uint16_t CompObstacleSet = 9;          // System class
	constexpr uint8_t EntityActive = 1;
	constexpr uint8_t EntityDestroyed = 2;
	enum class EObstacleShape : uint8_t
	{
		Block,
		Cylinder,
		Wall,
		Roof,
		Count
	};
	constexpr uint32_t ObstacleGrounded = 1u;   // shape Data 4 bit 0: it stands on the ground
	constexpr uint32_t ObstacleHidden = 2u;     // bit 1: not told to the flight computers
	constexpr uint32_t SetDestination = 1u;     // set Data 5 bit 0: the destination is marked
	struct FObstacleShape
	{
		EObstacleShape Shape = EObstacleShape::Block;
		float HalfLengthM = 0.0f; // along the heading (a cylinder: its radius)
		float HalfWidthM = 0.0f;  // across it (a cylinder: its radius)
		float HeightM = 0.0f;     // from the bottom (the entity's altitude) to the top
		bool bGrounded = false;
		bool bHidden = false;
		uint16_t Number = 0;      // the number the user sees
		uint16_t Group = 0;       // its channel (0: none)
		bool bValid = false;      // sizes finite and positive, shape known
	};
	FObstacleShape DecodeObstacleShape(const AzosCigi::FComponent& C);
	struct FObstacleSet
	{
		uint32_t Revision = 0;
		uint32_t Count = 0;
		uint16_t Proximity = 0; // the obstacle of the flight computers' proximity alert (0: none)
		uint16_t Hit = 0;       // the obstacle hit (0: none)
		bool bDestination = false;
	};
	FObstacleSet DecodeObstacleSet(const AzosCigi::FComponent& C);
	/** The obstacle slot of an entity (0 .. MaxObstacles - 1), or -1. */
	int ObstacleSlot(uint16_t EntityId);

	/**
	 * Geometry in an obstacle's own frame, metres: x along its heading, y across, z up from its
	 * bottom. Inside: the point is in the obstacle grown by Margin. SegmentEntry: the fraction
	 * (0..1) of the segment A..B where it first enters the grown obstacle, or -1 when it does not;
	 * 0 when A is inside.
	 */
	bool InsideObstacle(const FObstacleShape& S, const double P[3], double Margin);
	double SegmentEntry(const FObstacleShape& S, const double A[3], const double B[3], double Margin);
}
