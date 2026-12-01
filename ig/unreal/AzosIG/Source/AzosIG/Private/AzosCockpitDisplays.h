// Live cockpit displays: the simulator's display pages (groundstation/display.html?d=pfd|nd|eng|cas,
// docs/icd/ground-station-protocol.md "Display page") on the glTF model's SCREEN_* meshes.
//
// Each page has an off-screen browser (Unreal's WebBrowser module, Chromium Embedded) that a widget
// renderer draws into a render target at a fixed rate; the screen material (M_AzosScreen) shows it
// as emissive light behind a slightly reflective cover glass, inside the model's bezel. Screens that
// show the same page (the PFD and the standby) share its browser and picture. Without the page
// (simulator not running, wrong port, page missing) a screen stays dark and the page is asked for
// again every few seconds; when the host stops sending, the screens go dark and reload when it is
// back. The pictures are only redrawn while the camera is near the cockpit, and the browsers pause
// while they are out of view. Settings: [AzosIG] Display* in Config/DefaultGame.ini, -AzosDisplay*.
#pragma once

#include "CoreMinimal.h"
#include "UObject/Object.h"

#include "AzosCockpitDisplays.generated.h"

class FWidgetRenderer;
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
	int32 Port = 8080;            // the simulator's web server
	int32 Width = 0;              // browser and picture, pixels; 0 x 0: the page's own size
	int32 Height = 0;
	int32 RateHz = 30;            // browser paints and picture updates per second
	float Brightness = 600.0f;    // white of a lit screen, cd/m2 (M_AzosScreen "Brightness")
};

UCLASS()
class UAzosCockpitDisplays : public UObject
{
	GENERATED_BODY()

public:
	void Configure(const FAzosDisplaySettings& InSettings) { Settings = InSettings; }
	/** One screen: the page it shows ("pfd", "nd", "eng", "cas") and the mesh whose sections show it. */
	void AddScreen(const FString& Page, UMeshComponent* Mesh);
	/**
	 * Every frame. HostIp: the simulator's address (no port; empty when unknown); bHostUp: its
	 * frames are arriving; bVisible: the camera is near the cockpit (screens are redrawn).
	 */
	void Update(double Now, const FString& HostIp, bool bHostUp, bool bVisible);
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
		Off,      // no host: dark
		Loading,
		Live,
		Failed,   // no page: dark, retry later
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
		FString Url;
		EState State = EState::Off;
		double Since = 0.0;      // time of the last state change
		double RetryAt = 0.0;
		int32 Failures = 0;
		bool bPaused = false;
		// the error of the last failed load (0: none), kept: Chromium then loads its own error page,
		// which completes like a good one
		TSharedRef<int32> LoadError = MakeShared<int32>(0);
	};

	FIntPoint PageSize(const FString& Page) const;
	FString MakeUrl(const FPage& P, const FString& HostIp) const;
	bool CreateBrowser(FPage& P, const FString& Url);
	void SetState(FPage& P, EState State, double Now);
	void SetPaused(FPage& P, bool bPaused);

	FAzosDisplaySettings Settings;
	TArray<FPage> Pages;
	int32 NumMeshes = 0;
	UPROPERTY()
	TArray<TObjectPtr<UTextureRenderTarget2D>> Targets;
	UPROPERTY()
	TArray<TObjectPtr<UMaterialInstanceDynamic>> Materials;
	double LastDraw = 0.0;
	bool bWarnedNoBrowser = false;
};
