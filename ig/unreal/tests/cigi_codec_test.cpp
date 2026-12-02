// Stand-alone test of the image generator's CIGI codec (AzosIG/Source/AzosIG/Private/Cigi) against
// the golden bytes of tools/cigi_golden.py, the same vectors the simulator's encoder is tested with.
// Build and run: python ig/unreal/tests/run_codec_test.py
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

int main()
{
	DecodeHostMessage();
	EncodeIgPackets();
	DecodeIgMessage();
	DecodeLittleEndian();
	Malformed();
	std::printf("IG CIGI codec: %d checks, %d failed\n", GChecks, GFailures);
	return GFailures == 0 ? 0 : 1;
}
