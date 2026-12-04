// Live cockpit displays: the simulator's display pages (groundstation/display.html?d=pfd|nd|eng|cas,
// docs/icd/ground-station-protocol.md "Display page") on the glTF model's SCREEN_* meshes.
//
// Each page has an off-screen browser (Unreal's WebBrowser module, Chromium Embedded) that a widget
// renderer draws into a render target at a fixed rate; the screen material (M_AzosScreen) shows it
// as emissive light behind a slightly reflective cover glass, inside the model's bezel. Screens that
// show the same page (the PFD and the standby) share its browser and picture.
//
// The pages come from the simulator's web server at the CIGI host's address, on the port the
// simulator gives in its System web server component (docs/icd/cigi-ig.md) unless a port is set.
// Before a browser opens a page the IG asks for it over HTTP and checks that it is the AZOS display
// page (<title>AZOS display</title> in the file); after loading, the browser's title must say so too
// ("AZOS display", or "AZOS PFD" etc. once the page's script has run). Anything else
// (no simulator, no port yet, another web server on that port, an error page) leaves the screen dark
// and the page is asked for again every few seconds; when the host stops sending, the screens go
// dark and reload when it is back. The pictures are only redrawn while the camera is near the
// cockpit, and the browsers pause while they are out of view. Settings: [AzosIG] Display* in
// Config/DefaultGame.ini, -AzosDisplay*.
//
// The same machinery shows the pilot guidance's overlay page (overlay.html?ig=1, title "AZOS
// overlay", docs/icd/ground-station-protocol.md "Overlay page") as a transparent picture without a
// mesh (AddPicture): the director draws it over the outside view (GetPicture).
#pragma once

#include "CoreMinimal.h"
#include "UObject/Object.h"

#include "AzosCockpitDisplays.generated.h"

class FWidgetRenderer;
class IHttpRequest;
class IWebBrowserWindow;
class SVirtualWindow;
class SWebBrowserView;
class UMaterialInstanceDynamic;
class UMeshComponent;
class UTextureRenderTarget2D;

struct FAzosDisplaySettings
{
	bool bEnabled = true;
	/** {host}, {port}, {page}, {w}, {h} are filled in. */
	FString UrlPattern = TEXT("http://{host}:{port}/display.html?d={page}&w={w}&h={h}");
	int32 Port = 0;               // the simulator's web server; 0: the port the simulator gives over CIGI
	int32 Width = 0;              // browser and picture, pixels; 0 x 0: the page's own size
	int32 Height = 0;
	int32 RateHz = 30;            // browser paints and picture updates per second
	float Brightness = 600.0f;    // white of a lit screen, cd/m2 (M_AzosScreen "Brightness")
	FString Title = TEXT("AZOS display"); // the page's <title>: anything else is not shown
	bool bTransparent = false;    // the page's background is transparent (the overlay)
};

UCLASS()
class UAzosCockpitDisplays : public UObject
{
	GENERATED_BODY()

public:
	/** Title of the AZOS display page (groundstation/display.html): a page without it is not shown. */
	static const TCHAR* const PageTitle;
	/** The title of a loaded page: Expected (PageTitle for the display pages), or "AZOS PFD" etc.
	 *  (set by the display page's script). */
	static bool IsPageTitle(const FString& Title, const FString& Page, const FString& Expected = PageTitle);

	void Configure(const FAzosDisplaySettings& InSettings) { Settings = InSettings; }
	/** One screen: the page it shows ("pfd", "nd", "eng", "cas") and the mesh whose sections show it. */
	void AddScreen(const FString& Page, UMeshComponent* Mesh);
	/** A page without a mesh, Size pixels: its picture is drawn by the caller (GetPicture). */
	void AddPicture(const FString& Page, FIntPoint Size);
	/** The picture of a page while it shows the AZOS page (else nullptr: draw nothing). */
	UTextureRenderTarget2D* GetPicture(const FString& Page) const;
	/**
	 * Every frame. HostIp: the simulator's address (no port; empty when unknown); Port: its web
	 * server (0: not known yet); bHostUp: its frames are arriving; bVisible: the camera is near the
	 * cockpit (screens are redrawn).
	 */
	void Update(double WallNow, const FString& HostIp, int32 Port, bool bHostUp, bool bVisible);
	/** Close the browsers (end of play). */
	void Shutdown();

	/** Pages (one browser each) and how many of them are showing. */
	int32 NumPages() const { return Pages.Num(); }
	int32 NumLive() const;
	int32 NumScreens() const { return NumMeshes; }

	virtual void BeginDestroy() override;

private:
	enum class EState : uint8
	{
		Off,      // no host or no port: dark
		Checking, // asking the web server whether this is the AZOS display page
		Loading,
		Live,
		Failed,   // no page, or not the AZOS display page: dark, retry later
	};
	/** Answer to the page check, filled in when the HTTP request completes. */
	struct FCheck
	{
		bool bDone = false;
		bool bAnswered = false;  // the web server answered
		int32 Code = 0;          // its HTTP status
		bool bAzosPage = false;  // the answer is the AZOS display page
	};
	struct FPage
	{
		FString Page;
		FIntPoint Size;
		UTextureRenderTarget2D* Target = nullptr;     // also in Targets (kept alive)
		UMaterialInstanceDynamic* Material = nullptr; // also in Materials
		TSharedPtr<IWebBrowserWindow> Browser;
		TSharedPtr<SWebBrowserView> View;
		TSharedPtr<SVirtualWindow> Window;
		FWidgetRenderer* Renderer = nullptr;
		TSharedPtr<IHttpRequest> Request;             // the page check in flight
		TSharedRef<FCheck> Check = MakeShared<FCheck>();
		FString Url;
		EState State = EState::Off;
		double Since = 0.0;      // time of the last state change
		double LoadedAt = -1.0;  // the browser finished loading (its title is checked from then on)
		double RetryAt = 0.0;
		int32 Failures = 0;
		FString LastWhy;         // the last failure (a new one is logged at once)
		bool bPaused = false;
		bool bDrawn = false;     // the picture has been drawn since the page went live
		// the error of the last failed load (0: none), kept: Chromium then loads its own error page,
		// which completes like a good one
		TSharedRef<int32> LoadError = MakeShared<int32>(0);
	};

	FIntPoint PageSize(const FString& Page) const;
	FPage& NewPage(const FString& Page, FIntPoint Size);
	FString MakeUrl(const FPage& P, const FString& HostIp, int32 Port) const;
	bool CreateBrowser(FPage& P, const FString& Url);
	void StartCheck(FPage& P, double Now);
	void CancelCheck(FPage& P);
	void Open(FPage& P, double Now);
	void Fail(FPage& P, const FString& Why, double Now);
	void SetState(FPage& P, EState State, double Now);
	void SetPaused(FPage& P, bool bPaused);

	FAzosDisplaySettings Settings;
	TArray<FPage> Pages;
	int32 NumMeshes = 0;
	UPROPERTY()
	TArray<TObjectPtr<UTextureRenderTarget2D>> Targets;
	UPROPERTY()
	TArray<TObjectPtr<UMaterialInstanceDynamic>> Materials;
	double LastUpdate = 0.0;     // wall time of the last Update
	double Clock = 0.0;          // the pages' clock (s): wall time with hung frames cut short
	double LastDraw = 0.0;
	double NoPortSince = -1.0;   // the host is up but has given no web server port since then
	bool bWarnedNoPort = false;
	int32 LastPort = 0;
	bool bWarnedNoBrowser = false;
};
