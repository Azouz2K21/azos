// Stand-alone test of the image generator's CIGI codec (AzosIG/Source/AzosIG/Private/Cigi) against
// the golden bytes of tools/cigi_golden.py, the same vectors the simulator's encoder is tested with,
// and of what the AZOS components and events mean (AzosScene: simulation state, start check, crash
// text, hull segments, contact filter, start spot search).
// Build and run: python ig/unreal/tests/run_codec_test.py
#include "AzosScene.h"
#include "CigiCodec.h"

#include <cmath>
#include <cstdio>
#include <cstring>
#include <vector>

#include "cigi_golden.inc"

using namespace AzosCigi;

static int GFailures = 0;
static int GChecks = 0;

#define CHECK(c)                                                       \
	do                                                                 \
	{                                                                  \
		++GChecks;                                                     \
		if (!(c))                                                      \
		{                                                              \
			++GFailures;                                               \
			std::printf("  FAIL %s:%d: %s\n", __FILE__, __LINE__, #c); \
		}                                                              \
	} while (0)
#define NEAR(a, b, tol) CHECK(std::fabs(static_cast<double>(a) - static_cast<double>(b)) <= (tol))

static std::vector<uint8_t> Cat(std::initializer_list<std::pair<const unsigned char*, size_t>> Parts)
{
	std::vector<uint8_t> M;
	for (const auto& P : Parts)
	{
		M.insert(M.end(), P.first, P.first + P.second);
	}
	return M;
}
#define PART(g) std::make_pair(g, sizeof(g))

static void DecodeHostMessage()
{
	const std::vector<uint8_t> M = Cat({ PART(g_ig_ctrl), PART(g_entity), PART(g_component), PART(g_artpart), PART(g_rate),
		PART(g_celestial), PART(g_atmos), PART(g_weather), PART(g_view_ctrl), PART(g_view_def), PART(g_hot_req) });
	FReader R;
	FPacket P;
	CHECK(R.Begin(M.data(), M.size(), IdIgCtrl) == EStatus::Ok);
	CHECK(!R.IsLittleEndian());

	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdIgCtrl && P.Known);
	CHECK(P.IgCtrl.Database == 5 && P.IgCtrl.Mode == 1 && P.IgCtrl.TimestampValid && P.IgCtrl.Extrapolation);
	CHECK(P.IgCtrl.Minor == 3 && P.IgCtrl.HostFrame == 0x01020304u && P.IgCtrl.Timestamp == 0x0A0B0C0Du);
	CHECK(P.IgCtrl.LastIgFrame == 0x11223344u);

	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdEntity);
	const FEntity& E = P.Entity;
	CHECK(E.Id == 0x0102 && E.State == 1 && !E.Attach && E.Collision && !E.InheritAlpha && E.Clamp == 2);
	CHECK(E.AnimDir && !E.AnimLoop && E.AnimState == 3 && E.Extrapolation && E.Alpha == 200);
	CHECK(E.Type == 135 && E.Parent == 7);
	NEAR(E.Roll, -12.5, 0.0);
	NEAR(E.Pitch, 3.25, 0.0);
	NEAR(E.Yaw, 271.75, 0.0);
	NEAR(E.Lat, 52.3105, 0.0);
	NEAR(E.Lon, 4.7683, 0.0);
	NEAR(E.Alt, 123.456, 0.0);

	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent);
	CHECK(P.Component.Id == 7 && P.Component.Instance == 0 && P.Component.Class == 13 && P.Component.State == 2);
	CHECK(P.Component.Data[0] == 0x3F800000u && P.Component.Data[5] == 0xFFFFFFFFu);
	NEAR(FloatFromWord(P.Component.Data[0]), 1.0, 0.0);

	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdArtPart);
	const FArtPart& A = P.ArtPart;
	CHECK(A.Part == 2 && A.PartEnable && !A.XEn && !A.YEn && !A.ZEn && A.RollEn && A.PitchEn && A.YawEn);
	NEAR(A.X, 0.5, 0.0);
	NEAR(A.Y, -0.25, 0.0);
	NEAR(A.Z, 0.125, 0.0);
	NEAR(A.Roll, 8.5, 0.0);
	NEAR(A.Pitch, -1.75, 0.0);

	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdRate);
	CHECK(P.Rate.Part == 1 && P.Rate.ApplyToPart && !P.Rate.Local);
	NEAR(P.Rate.Z, -3.0, 0.0);
	NEAR(P.Rate.Yaw, 2377.75, 0.0);

	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdCelestial);
	CHECK(P.Celestial.Hour == 14 && P.Celestial.Minute == 30 && P.Celestial.Date == 6212026u);
	CHECK(P.Celestial.Ephemeris && P.Celestial.Sun && P.Celestial.Moon && P.Celestial.Stars && P.Celestial.DateValid);
	NEAR(P.Celestial.StarIntensity, 100.0, 0.0);

	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdAtmos);
	CHECK(P.Atmos.Enable && P.Atmos.Humidity == 80);
	NEAR(P.Atmos.Temp, 15.0, 0.0);
	NEAR(P.Atmos.Visibility, 9999.0, 0.0);
	NEAR(P.Atmos.WindH, 5.5, 0.0);
	NEAR(P.Atmos.WindV, -0.5, 0.0);
	NEAR(P.Atmos.WindDir, 270.0, 0.0);
	NEAR(P.Atmos.Pressure, 1013.25, 0.0);

	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdWeather);
	const FWeather& W = P.Weather;
	CHECK(W.Layer == 1 && W.Humidity == 90 && W.Enable && W.Scud && !W.RandomWinds && W.Lightning);
	CHECK(W.CloudType == 9 && W.Scope == 0 && W.Severity == 3);
	NEAR(W.Temp, 10.0, 0.0);
	NEAR(W.Visibility, 60.0, 0.0);
	NEAR(W.Coverage, 62.5, 0.0);
	NEAR(W.Base, 450.0, 0.0);
	NEAR(W.Thickness, 1237.5, 0.0);
	NEAR(W.Transition, 150.0, 0.0);
	NEAR(W.WindH, 7.0, 0.0);
	NEAR(W.WindDir, 225.0, 0.0);
	NEAR(W.Pressure, 1013.25, 0.0);

	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdViewCtrl);
	CHECK(P.ViewCtrl.XEn && P.ViewCtrl.YEn && P.ViewCtrl.ZEn && P.ViewCtrl.RollEn && P.ViewCtrl.PitchEn && P.ViewCtrl.YawEn);
	NEAR(P.ViewCtrl.X, 1.875, 0.0);
	NEAR(P.ViewCtrl.Z, -0.5, 0.0);
	NEAR(P.ViewCtrl.Pitch, -5.0, 0.0);
	NEAR(P.ViewCtrl.Yaw, 10.0, 0.0);

	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdViewDef);
	const FViewDef& V = P.ViewDef;
	CHECK(V.NearEn && V.FarEn && V.LeftEn && V.RightEn && !V.TopEn && !V.BottomEn && V.Mirror == 1);
	CHECK(V.PixelReplication == 2 && V.Ortho && V.Reorder && V.ViewType == 5);
	NEAR(V.Near, 0.0625, 0.0);
	NEAR(V.Far, 300000.0, 0.0);
	NEAR(V.Left, -45.0, 0.0);
	NEAR(V.Right, 45.0, 0.0);

	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdHotReq);
	CHECK(P.HotReq.Id == 3 && P.HotReq.Type == 2 && P.HotReq.Coord == 1 && P.HotReq.UpdatePeriod == 9);
	NEAR(P.HotReq.Lat, 52.0, 0.0);
	NEAR(P.HotReq.Lon, 5.0, 0.0);
	NEAR(P.HotReq.Alt, 10.0, 0.0);

	CHECK(R.Next(P) == EStatus::End);
}

static void EncodeIgPackets()
{
	uint8_t Buf[64];
	{
		FWriter W(Buf, sizeof(Buf));
		FSof S {};
		S.Database = -3;
		S.Mode = 1;
		S.TimestampValid = true;
		S.Minor = 3;
		S.IgFrame = 0x00ABCDEFu;
		S.Timestamp = 12345678u;
		S.LastHostFrame = 0x55u;
		CHECK(W.PutSof(S) == EStatus::Ok);
		CHECK(W.Length() == sizeof(g_sof) && std::memcmp(Buf, g_sof, sizeof(g_sof)) == 0);
	}
	{
		FWriter W(Buf, sizeof(Buf));
		FHotResp H {};
		H.Id = 0;
		H.Valid = true;
		H.Type = 1;
		H.HostFrameLsn = 0xA;
		H.Height = -3.25;
		CHECK(W.PutHotResp(H) == EStatus::Ok);
		CHECK(W.Length() == sizeof(g_hot_resp) && std::memcmp(Buf, g_hot_resp, sizeof(g_hot_resp)) == 0);
	}
	{
		FWriter W(Buf, sizeof(Buf));
		FHotXResp H {};
		H.Id = 5;
		H.Valid = true;
		H.HostFrameLsn = 2;
		H.Hat = 12.5;
		H.Hot = -1.5;
		H.Material = 7;
		H.NormalAz = 90.0f;
		H.NormalEl = 80.0f;
		CHECK(W.PutHotXResp(H) == EStatus::Ok);
		CHECK(W.Length() == sizeof(g_hot_xresp) && std::memcmp(Buf, g_hot_xresp, sizeof(g_hot_xresp)) == 0);
	}
	{
		FWriter W(Buf, sizeof(Buf));
		FEvent E {};
		E.Id = 1;
		E.Data[0] = 0x00000307u;
		E.Data[1] = 0x3F000000u;
		E.Data[2] = 0x00050002u;
		CHECK(W.PutEvent(E) == EStatus::Ok);
		CHECK(W.Length() == sizeof(g_event) && std::memcmp(Buf, g_event, sizeof(g_event)) == 0);
	}
	{
		FWriter W(Buf, SizeSof + SizeHotResp - 1);
		FSof S {};
		FHotResp H {};
		CHECK(W.PutSof(S) == EStatus::Ok);
		CHECK(W.PutHotResp(H) == EStatus::Overflow);
		CHECK(W.Length() == SizeSof && W.Overflowed());
	}
}

static void DecodeIgMessage()
{
	const std::vector<uint8_t> M = Cat({ PART(g_sof), PART(g_hot_resp), PART(g_hot_xresp), PART(g_event) });
	FReader R;
	FPacket P;
	CHECK(R.Begin(M.data(), M.size(), IdSof) == EStatus::Ok);
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdSof && P.Sof.Database == -3 && P.Sof.Mode == 1 && P.Sof.Minor == 3);
	CHECK(P.Sof.TimestampValid && !P.Sof.EarthModelHost && P.Sof.IgFrame == 0x00ABCDEFu && P.Sof.LastHostFrame == 0x55u);
	CHECK(R.Next(P) == EStatus::Ok && P.HotResp.Valid && P.HotResp.Type == 1 && P.HotResp.HostFrameLsn == 0xA);
	NEAR(P.HotResp.Height, -3.25, 0.0);
	CHECK(R.Next(P) == EStatus::Ok && P.HotXResp.Id == 5 && P.HotXResp.Material == 7u);
	NEAR(P.HotXResp.Hot, -1.5, 0.0);
	NEAR(P.HotXResp.NormalEl, 80.0, 0.0);
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdEvent && P.Event.Id == 1 && P.Event.Data[0] == 0x00000307u);
	CHECK(P.Event.Data[1] == 0x3F000000u && P.Event.Data[2] == 0x00050002u);
	CHECK(R.Next(P) == EStatus::End);
}

static void DecodeLittleEndian()
{
	FReader R;
	FPacket P;
	CHECK(R.Begin(g_le_host_msg, sizeof(g_le_host_msg), IdIgCtrl) == EStatus::Ok);
	CHECK(R.IsLittleEndian());
	CHECK(R.Next(P) == EStatus::Ok && P.IgCtrl.HostFrame == 0x01020304u && P.IgCtrl.Timestamp == 0x0A0B0C0Du);
	CHECK(R.Next(P) == EStatus::Ok && P.Entity.Id == 0x0102);
	NEAR(P.Entity.Yaw, 271.75, 0.0);
	NEAR(P.Entity.Lat, 52.3105, 0.0);
	NEAR(P.Entity.Alt, 123.456, 0.0);
	CHECK(R.Next(P) == EStatus::Ok && P.Component.Data[0] == 0x3F800000u);
	CHECK(R.Next(P) == EStatus::Ok && P.HotReq.Id == 3);
	NEAR(P.HotReq.Lon, 5.0, 0.0);
	CHECK(R.Next(P) == EStatus::End);
	CHECK(R.Begin(g_le_ig_msg, sizeof(g_le_ig_msg), IdSof) == EStatus::Ok);
	CHECK(R.Next(P) == EStatus::Ok && P.Sof.IgFrame == 0x00ABCDEFu);
	CHECK(R.Next(P) == EStatus::Ok);
	NEAR(P.HotResp.Height, -3.25, 0.0);
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdHotXResp);
	CHECK(R.Next(P) == EStatus::Ok && P.Event.Id == 1 && P.Event.Data[2] == 0x00050002u);
	CHECK(R.Next(P) == EStatus::End);
}

static void Malformed()
{
	FReader R;
	FPacket P;
	std::vector<uint8_t> M(g_ig_ctrl, g_ig_ctrl + sizeof(g_ig_ctrl));
	CHECK(R.Begin(M.data(), 1, IdIgCtrl) == EStatus::Short);
	CHECK(R.Begin(g_sof, sizeof(g_sof), IdIgCtrl) == EStatus::First);
	CHECK(R.Begin(M.data(), M.size() - 1, IdIgCtrl) == EStatus::Short);
	M[1] = 23;
	CHECK(R.Begin(M.data(), M.size(), IdIgCtrl) == EStatus::Size);
	M[1] = 24;
	M[2] = 2;
	CHECK(R.Begin(M.data(), M.size(), IdIgCtrl) == EStatus::Version);
	M[2] = 3;
	M[6] = 0x12;
	CHECK(R.Begin(M.data(), M.size(), IdIgCtrl) == EStatus::Magic);
	M[6] = 0x80;
	// unknown packet skipped by size, then an entity
	const uint8_t Unknown[8] = { 200, 8, 0xEE, 0xEE, 0xEE, 0xEE, 0xEE, 0xEE };
	M.insert(M.end(), Unknown, Unknown + sizeof(Unknown));
	M.insert(M.end(), g_entity, g_entity + sizeof(g_entity));
	CHECK(R.Begin(M.data(), M.size(), IdIgCtrl) == EStatus::Ok);
	CHECK(R.Next(P) == EStatus::Ok);
	CHECK(R.Next(P) == EStatus::Ok && P.Id == 200 && !P.Known);
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdEntity);
	CHECK(R.Next(P) == EStatus::End);
	// truncated entity
	CHECK(R.Begin(M.data(), M.size() - 1, IdIgCtrl) == EStatus::Ok);
	(void)R.Next(P);
	(void)R.Next(P);
	CHECK(R.Next(P) == EStatus::Short);
	// size below the header, and a known packet with the wrong size
	M[sizeof(g_ig_ctrl) + 1] = 1;
	CHECK(R.Begin(M.data(), M.size(), IdIgCtrl) == EStatus::Ok);
	(void)R.Next(P);
	CHECK(R.Next(P) == EStatus::Size);
	M[sizeof(g_ig_ctrl) + 1] = 8;
	M[sizeof(g_ig_ctrl) + 8 + 1] = 40;
	CHECK(R.Begin(M.data(), M.size(), IdIgCtrl) == EStatus::Ok);
	(void)R.Next(P);
	(void)R.Next(P);
	CHECK(R.Next(P) == EStatus::Size);
	CHECK(std::strcmp(StatusText(EStatus::Magic), StatusText(EStatus::Size)) != 0);
}

// The AZOS meaning of the solid-scenery packets (AzosScene) against the same golden bytes
static void SolidScenery()
{
	using namespace AzosScene;
	const std::vector<uint8_t> M = Cat({ PART(g_ig_ctrl), PART(g_coll_seg_def), PART(g_comp_sim_state), PART(g_comp_crash_text) });
	FReader R;
	FPacket P;
	CHECK(R.Begin(M.data(), M.size(), IdIgCtrl) == EStatus::Ok);
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdIgCtrl);

	// a hull segment: body axes, the packet's z down becomes z up
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdCollSegDef && P.Known);
	CHECK(P.CollSegDef.Entity == 0 && P.CollSegDef.Segment == 7 && P.CollSegDef.Enable && P.CollSegDef.MaterialMask == 3u);
	NEAR(P.CollSegDef.X1, 5.125, 0.0);
	NEAR(P.CollSegDef.Z1, -1.5, 0.0);
	NEAR(P.CollSegDef.Y2, 0.25, 0.0);
	const FHullSegment Seg = DecodeHullSegment(P.CollSegDef);
	CHECK(Seg.bEnabled && Seg.Mask == (MaterialTerrain | MaterialBuilding));
	NEAR(Seg.A[0], 5.125, 0.0);
	NEAR(Seg.A[1], 0.0, 0.0);
	NEAR(Seg.A[2], 1.5, 0.0);
	NEAR(Seg.B[0], -5.125, 0.0);
	NEAR(Seg.B[1], 0.25, 0.0);
	NEAR(Seg.B[2], 1.5, 0.0);
	FCollSegDef Bad = P.CollSegDef;
	Bad.X2 = std::nanf("");
	CHECK(!DecodeHullSegment(Bad).bEnabled);

	// the simulation state: crashed, start check 5 wanted, on the ground, the simulator's ground
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent && P.Component.Class == 13 && P.Component.Id == 2);
	const FSimState St = DecodeSimState(P.Component);
	CHECK(St.State == SimCrashed && St.CheckSerial == 5u && St.bOnGround && St.bCheckPending && !St.bStartMoved && St.bHaveSimGround);
	NEAR(St.Speed, 1.0, 0.0);
	NEAR(St.SimGroundMslM, 37.5, 0.0);
	NEAR(St.StartMovedM, 0.0, 0.0);
	// an older simulator sends only the state and the speed: no check, no ground
	FComponent Old {};
	Old.State = SimPaused;
	Old.Data[0] = 0x3F800000u;
	const FSimState StOld = DecodeSimState(Old);
	CHECK(StOld.State == SimPaused && StOld.CheckSerial == 0u && !StOld.bCheckPending && !StOld.bHaveSimGround && !StOld.bOnGround);
	Old.State = 9;
	CHECK(DecodeSimState(Old).State == SimRunning);
	FComponent Moved = P.Component;
	Moved.Data[2] = FlagMoved | FlagSimGround;
	Moved.Data[4] = 0x41F00000u; // 30.0
	CHECK(DecodeSimState(Moved).bStartMoved && !DecodeSimState(Moved).bCheckPending);
	NEAR(DecodeSimState(Moved).StartMovedM, 30.0, 0.0);

	// the crash text: three parts of 24 characters
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent && P.Component.Class == 13 && P.Component.Id == 7);
	FCrashText Text;
	char Whole[CrashTextParts * TextChars + 1];
	CHECK(Text.Take(P.Component) && Text.Kind == CrashHit);
	Text.Get(Whole);
	CHECK(std::strcmp(Whole, "Collision: main rotor wi") == 0);
	FComponent Part1 = P.Component;
	Part1.Instance = 1;
	const char* Rest = "th a building";
	for (int I = 0; I < 6; ++I)
	{
		Part1.Data[I] = 0;
	}
	for (int I = 0; Rest[I] != 0; ++I)
	{
		Part1.Data[I / 4] |= static_cast<uint32_t>(static_cast<unsigned char>(Rest[I])) << (8 * (3 - I % 4));
	}
	CHECK(Text.Take(Part1));
	Text.Get(Whole);
	CHECK(std::strcmp(Whole, "Collision: main rotor with a building") == 0);
	FComponent Part9 = Part1;
	Part9.Instance = 3;
	CHECK(!Text.Take(Part9));
	Part1.Data[0] = 0x41074200u; // an A, a bell, a B, the end
	char One[TextChars];
	CHECK(DecodeText(Part1, One) == 3 && One[0] == 65 && One[1] == 63 && One[2] == 66 && One[3] == 0);
	Text.Clear();
	Text.Get(Whole);
	CHECK(Whole[0] == 0 && Text.Kind == 0);
	CHECK(R.Next(P) == EStatus::End);

	// what the IG sends: the contact report and the start check answer, as the golden bytes
	uint8_t Buf[64];
	{
		FWriter W(Buf, sizeof(Buf));
		FCollSegNotif N {};
		N.Entity = 0;
		N.Segment = 7;
		N.Material = MaterialBuilding;
		N.Distance = 3.25f;
		CHECK(W.PutCollSegNotif(N) == EStatus::Ok && W.Length() == sizeof(g_coll_seg_notif));
		CHECK(std::memcmp(Buf, g_coll_seg_notif, sizeof(g_coll_seg_notif)) == 0);
		FWriter Small(Buf, SizeCollSegNotif - 1);
		CHECK(Small.PutCollSegNotif(N) == EStatus::Overflow && Small.Length() == 0);
	}
	{
		FWriter W(Buf, sizeof(Buf));
		FSpotAnswer A;
		A.Serial = 0x30005u; // only the low 16 bits go out
		A.Result = ESpotResult::Move;
		A.Why = ESpotWhy::Inside;
		A.NorthM = 12.5f;
		A.EastM = -40.0f;
		CHECK(W.PutEvent(EncodeSpot(A)) == EStatus::Ok && W.Length() == sizeof(g_event_spot));
		CHECK(std::memcmp(Buf, g_event_spot, sizeof(g_event_spot)) == 0);
		CHECK(std::strcmp(SpotWhyText(ESpotWhy::Inside), SpotWhyText(ESpotWhy::Near)) != 0);
	}
	// and the report read back (as a host does)
	{
		const std::vector<uint8_t> Ig = Cat({ PART(g_sof), PART(g_coll_seg_notif), PART(g_event_spot) });
		CHECK(R.Begin(Ig.data(), Ig.size(), IdSof) == EStatus::Ok);
		CHECK(R.Next(P) == EStatus::Ok);
		CHECK(R.Next(P) == EStatus::Ok && P.Id == IdCollSegNotif && P.CollSegNotif.Segment == 7 && !P.CollSegNotif.EntityHit);
		CHECK(P.CollSegNotif.Material == 2u);
		NEAR(P.CollSegNotif.Distance, 3.25, 0.0);
		CHECK(R.Next(P) == EStatus::Ok && P.Id == IdEvent && P.Event.Id == EventSpot);
		CHECK(R.Next(P) == EStatus::End);
	}

	// contacts count in the second frame in a row with the same kind of surface
	FContactFilter F(2);
	CHECK(!F.Step(MaterialBuilding));
	CHECK(F.Step(MaterialBuilding));
	CHECK(F.Step(MaterialBuilding));
	CHECK(!F.Step(0));
	CHECK(!F.Step(MaterialTerrain));
	CHECK(!F.Step(MaterialBuilding)); // another surface: counted afresh
	CHECK(F.Step(MaterialBuilding));
	F.Reset();
	CHECK(!F.Step(MaterialBuilding));

	// the search for a clear spot: rings 12 m apart, the nearest first, a place every 12 m, to 360 m
	double N = 0.0;
	double E = 0.0;
	double Last = 0.0;
	int Count = 0;
	while (SearchPlace(Count, 12.0, 360.0, N, E))
	{
		const double Rad = std::sqrt(N * N + E * E);
		CHECK(Rad >= Last - 1.0e-9 && Rad <= 360.0 + 1.0e-9);
		CHECK(std::fabs(Rad / 12.0 - std::round(Rad / 12.0)) < 1.0e-9);
		if (Count == 0)
		{
			NEAR(N, 12.0 * std::cos(3.14159265358979323846 / 8.0), 1.0e-9); // ring 1: 8 places, half a place on
		}
		Last = Rad;
		++Count;
		if (Count > 100000)
		{
			break;
		}
	}
	NEAR(Last, 360.0, 1.0e-9);
	CHECK(Count > 2000 && Count < 4000); // sum of 2 pi k for k = 1..30, about 2900
	CHECK(!SearchPlace(-1, 12.0, 360.0, N, E) && !SearchPlace(0, 0.0, 360.0, N, E) && !SearchPlace(0, 12.0, 5.0, N, E));
	std::printf("  start spot search: %d places within 360 m\n", Count);
}

// Pilot aids and the engine components (docs/icd/cigi-ig.md "Pilot aids") against the golden bytes
static void PilotAids()
{
	using namespace AzosScene;
	const std::vector<uint8_t> M = Cat({ PART(g_ig_ctrl), PART(g_comp_pilot_aids), PART(g_comp_engine) });
	FReader R;
	FPacket P;
	CHECK(R.Begin(M.data(), M.size(), IdIgCtrl) == EStatus::Ok);
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdIgCtrl);

	// ALT and HOVER engaged; requests taken, modes valid, guidance there, advice on, help hidden;
	// MASTER CAUTION lit, MASTER WARNING not
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent && P.Component.Class == 13 && P.Component.Id == CompPilotAids);
	const FPilotAids A = DecodePilotAids(P.Component);
	CHECK(A.bRequests && A.bModesValid && A.bGuide && A.bAdvice && !A.bHelp && A.Modes == (ApAlt | ApHover));
	CHECK(A.bMasterCaution && !A.bMasterWarning);
	CHECK(std::strcmp(ApModeName(ApHover), "HOVER") == 0 && std::strcmp(ApModeName(ApFms), "FMS") == 0 &&
		  std::strcmp(ApModeName(3u), "---") == 0);
	// without the flight computers' telemetry the modes are not known; State 0: no requests
	FComponent C = P.Component;
	C.Data[1] = AidsRequests;
	CHECK(DecodePilotAids(C).Modes == 0u && !DecodePilotAids(C).bModesValid && DecodePilotAids(C).bRequests);
	C.State = 0;
	CHECK(!DecodePilotAids(C).bRequests);

	// engine 1 running at FLY: N1, TOT, torque, the switch and the state
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent && P.Component.Class == 0 && P.Component.Id == 5);
	const FEngine E = DecodeEngine(P.Component);
	CHECK(E.bRunning && E.Switch == SwitchFly && E.State == 5);
	NEAR(E.N1Pct, 98.5, 0.0);
	NEAR(E.TotC, 640.0, 0.0);
	NEAR(E.TorquePct, 55.0, 0.0);
	CHECK(std::strcmp(SwitchName(E.Switch), "FLY") == 0 && std::strcmp(EngineWord(E.State), "FLY") == 0);
	CHECK(std::strcmp(EngineWord(1), "STARTING") == 0 && std::strcmp(EngineWord(3), "STARTING") == 0 &&
		  std::strcmp(EngineWord(8), "STOPPING") == 0 && std::strcmp(EngineWord(Unknown), "---") == 0);
	// an older simulator: Data 4 and 5 are 0, neither is known
	FComponent Old = P.Component;
	Old.Data[3] = 0;
	Old.Data[4] = 0;
	CHECK(DecodeEngine(Old).Switch == Unknown && DecodeEngine(Old).State == Unknown);
	Old.Data[3] = 4;
	Old.Data[4] = 13;
	CHECK(DecodeEngine(Old).Switch == Unknown && DecodeEngine(Old).State == Unknown);
	CHECK(std::strcmp(SwitchName(Unknown), "---") == 0);
	CHECK(R.Next(P) == EStatus::End);
}

static void Obstacles()
{
	using namespace AzosScene;
	const std::vector<uint8_t> M = Cat({ PART(g_ig_ctrl), PART(g_comp_obst_shape), PART(g_comp_obst_set) });
	FReader R;
	FPacket P;
	CHECK(R.Begin(M.data(), M.size(), IdIgCtrl) == EStatus::Ok);
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdIgCtrl);

	// a block of obstacle entity 1000: 20 x 10 m, 25 m high, on the ground, obstacle 1
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent && P.Component.Class == 0 && P.Component.Id == CompObstacleShape);
	CHECK(ObstacleSlot(P.Component.Instance) == 0 && ObstacleSlot(999) == -1 && ObstacleSlot(1031) == 31 && ObstacleSlot(1032) == -1);
	const FObstacleShape S = DecodeObstacleShape(P.Component);
	CHECK(S.bValid && S.Shape == EObstacleShape::Block && S.bGrounded && !S.bHidden && S.Number == 1 && S.Group == 0);
	NEAR(S.HalfLengthM, 10.0, 0.0);
	NEAR(S.HalfWidthM, 5.0, 0.0);
	NEAR(S.HeightM, 25.0, 0.0);
	// the set: revision 7, 2 obstacles, the proximity alert on obstacle 2, none hit, a destination
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent && P.Component.Class == 13 && P.Component.Id == CompObstacleSet);
	const FObstacleSet T = DecodeObstacleSet(P.Component);
	CHECK(T.Revision == 7u && T.Count == 2u && T.Proximity == 2 && T.Hit == 0 && T.bDestination);
	CHECK(R.Next(P) == EStatus::End);
	// shapes and sizes that are no obstacle: not drawn
	AzosCigi::FComponent C = {};
	C.State = 4;
	C.Data[0] = C.Data[1] = C.Data[2] = 0x3F800000u; // 1 m
	CHECK(!DecodeObstacleShape(C).bValid);
	C.State = 1;
	CHECK(DecodeObstacleShape(C).bValid && DecodeObstacleShape(C).Shape == EObstacleShape::Cylinder);
	C.Data[2] = 0x7FC00000u; // NaN
	CHECK(!DecodeObstacleShape(C).bValid);

	// geometry: a box 20 x 10 x 25 m and a cylinder of 8 m radius, 40 m high
	const double In[3] = { 9.0, -4.0, 24.0 }, Out[3] = { 11.0, 0.0, 10.0 }, Over[3] = { 0.0, 0.0, 26.0 };
	CHECK(InsideObstacle(S, In, 0.0) && !InsideObstacle(S, Out, 0.0) && InsideObstacle(S, Out, 1.5) && !InsideObstacle(S, Over, 0.5));
	FObstacleShape Cyl = S;
	Cyl.Shape = EObstacleShape::Cylinder;
	Cyl.HalfLengthM = Cyl.HalfWidthM = 8.0f;
	Cyl.HeightM = 40.0f;
	const double Corner[3] = { 7.0, 7.0, 5.0 }; // in the box of the circle, not in the circle
	CHECK(!InsideObstacle(Cyl, Corner, 0.0) && InsideObstacle(Cyl, Corner, 2.0));
	// a camera 40 m behind the pivot, through the box: enters at x = 10 (+0.5 m margin)
	const double A[3] = { -30.0, 0.0, 10.0 }, B[3] = { 30.0, 0.0, 10.0 };
	NEAR(SegmentEntry(S, A, B, 0.5), (-10.5 - -30.0) / 60.0, 1e-12);
	NEAR(SegmentEntry(S, B, A, 0.5), (30.0 - 10.5) / 60.0, 1e-12);
	const double High[3] = { -30.0, 0.0, 30.0 }, High2[3] = { 30.0, 0.0, 30.0 };
	CHECK(SegmentEntry(S, High, High2, 0.5) < 0.0); // over the top
	NEAR(SegmentEntry(S, In, B, 0.5), 0.0, 0.0);      // starts inside
	// the cylinder: from 20 m out along x, enters at 8 + 0.5 m
	const double Ca[3] = { 20.0, 0.0, 10.0 }, Cb[3] = { -20.0, 0.0, 10.0 };
	NEAR(SegmentEntry(Cyl, Ca, Cb, 0.5), (20.0 - 8.5) / 40.0, 1e-12);
	const double Cc[3] = { 20.0, 9.0, 10.0 }, Cd[3] = { -20.0, 9.0, 10.0 };
	CHECK(SegmentEntry(Cyl, Cc, Cd, 0.5) < 0.0); // passes beside it
	// a vertical segment down onto the roof
	const double Va[3] = { 0.0, 0.0, 60.0 }, Vb[3] = { 0.0, 0.0, 0.0 };
	NEAR(SegmentEntry(S, Va, Vb, 0.0), (60.0 - 25.0) / 60.0, 1e-12);
}

static void RouteAndCamera()
{
	using namespace AzosScene;
	const std::vector<uint8_t> M = Cat({ PART(g_ig_ctrl), PART(g_comp_route), PART(g_comp_route_pt), PART(g_comp_viscam),
		PART(g_comp_vision), PART(g_comp_sensed_box) });
	FReader R;
	FPacket P;
	CHECK(R.Begin(M.data(), M.size(), IdIgCtrl) == EStatus::Ok);
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdIgCtrl);

	// the route: reference point 47.5 N 122.25 W, serial 3, 4 points, active point 2, READY, the FMS
	// engaged and turning
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent && P.Component.Class == 13 && P.Component.Id == CompRoute);
	const FRoute Rt = DecodeRoute(P.Component);
	CHECK(Rt.bOn && Rt.Serial == 3u && Rt.Count == 4 && Rt.Active == 2 && Rt.PathState == EPathState::Ready);
	CHECK(Rt.Flags == (RouteEngaged | RouteTurn));
	NEAR(Rt.RefLatDeg, 47.5, 0.0);
	NEAR(Rt.RefLonDeg, -122.25, 0.0);
	// point 1: 0.0078125 deg N, 0.015625 deg W of it, 187.5 m MSL, a fly-by turn of 252 m, waypoint 1
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent && P.Component.Class == 13 && P.Component.Id == CompRoutePoint);
	const FRoutePoint Pt = DecodeRoutePoint(P.Component);
	CHECK(Pt.bValid && Pt.Index == 1 && Pt.Type == WptFlyBy && Pt.PlanFlags == 0 && Pt.Waypoint == 1 && Pt.Serial == 3u);
	NEAR(Pt.DLatDeg, 0.0078125, 0.0);
	NEAR(Pt.DLonDeg, -0.015625, 0.0);
	NEAR(Pt.AltMslM, 187.5, 0.0);
	NEAR(Pt.TurnRadiusM, 252.0, 0.0);
	// the vision camera: 2 m ahead, 1 m left, 0.9 m below, 3 deg down, 500 px, 480 x 270 at 10 Hz
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent && P.Component.Class == 1 && P.Component.Instance == VisionViewId &&
		P.Component.Id == CompVisionCamera);
	const FVisionCamera Cam = DecodeVisionCamera(P.Component);
	CHECK(Cam.bValid && Cam.bOn && Cam.Width == 480 && Cam.Height == 270 && Cam.Fps == 10);
	NEAR(Cam.XM, 2.0, 0.0);
	NEAR(Cam.YM, -1.0, 0.0);
	NEAR(Cam.ZM, 0.9, 1e-6);
	NEAR(Cam.PitchDeg, -3.0, 0.0);
	NEAR(Cam.FocalPx, 500.0, 0.0);
	// the report: unit, cameras, valid, 1 obstacle, report 9 of picture 42, 85 ms old
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent && P.Component.Class == 13 && P.Component.Id == CompVisionReport);
	const FVisionReport Rep = DecodeVisionReport(P.Component);
	CHECK(Rep.bUnitOn && Rep.bCamerasOn && Rep.bReport && Rep.Status == 63u && Rep.Count == 1 && Rep.Counter == 9u && Rep.Frame == 42u &&
		Rep.AgeMs == 85u);
	CHECK(std::strcmp(VisionStatusText(Rep.Status), "") == 0 && std::strcmp(VisionStatusText(VisStCamL), "CAMERA FAULT") == 0 &&
		std::strcmp(VisionStatusText(VisStCamL | VisStCamR | VisStAlign), "NO NAVIGATION") == 0);
	// a sensed box of entity 1200: 12 x 8 m, at least 30 m high (top not seen), new, identity 5, 80 %
	CHECK(R.Next(P) == EStatus::Ok && P.Id == IdComponent && P.Component.Class == 0 && P.Component.Id == CompSensedBox);
	CHECK(SensedSlot(P.Component.Instance) == 0 && SensedSlot(1199) == -1 && SensedSlot(1207) == 7 && SensedSlot(1208) == -1);
	const FSensedBox B = DecodeSensedBox(P.Component);
	CHECK(B.bValid && B.bOpen && B.bNew && B.Id == 5 && B.ConfPct == 80 && B.Age == 1 && B.Frame == 42u);
	NEAR(B.HalfLengthM, 6.0, 0.0);
	NEAR(B.HalfWidthM, 4.0, 0.0);
	NEAR(B.HeightM, 30.0, 0.0);
	CHECK(R.Next(P) == EStatus::End);
	// no route, a count beyond the points, a point out of range or not finite: nothing drawn
	AzosCigi::FComponent C = {};
	CHECK(!DecodeRoute(C).bOn && DecodeRoute(C).Count == 0);
	C.State = 1;
	C.Data[5] = 49u;
	CHECK(!DecodeRoute(C).bOn);
	C = {};
	C.Instance = 48;
	CHECK(!DecodeRoutePoint(C).bValid);
	C.Instance = 0;
	C.Data[2] = 0x7FC00000u; // NaN
	CHECK(!DecodeRoutePoint(C).bValid);
	C = {};
	CHECK(!DecodeVisionCamera(C).bValid && !DecodeSensedBox(C).bValid);
}

int main()
{
	DecodeHostMessage();
	EncodeIgPackets();
	DecodeIgMessage();
	DecodeLittleEndian();
	Malformed();
	SolidScenery();
	PilotAids();
	Obstacles();
	RouteAndCamera();
	std::printf("IG CIGI codec: %d checks, %d failed\n", GChecks, GFailures);
	return GFailures == 0 ? 0 : 1;
}
