// See AzosCockpitDisplays.h.
#include "AzosCockpitDisplays.h"

#include "AzosAssets.h"
#include "AzosIG.h"
#include "Components/MeshComponent.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Framework/Application/SlateApplication.h"
#include "HttpModule.h"
#include "Interfaces/IHttpRequest.h"
#include "Interfaces/IHttpResponse.h"
#include "IWebBrowserSingleton.h"
#include "IWebBrowserWindow.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "RenderDeferredCleanup.h"
#include "Rendering/SlateRenderer.h"
#include "SWebBrowserView.h"
#include "Slate/WidgetRenderer.h"
#include "WebBrowserModule.h"
#include "Widgets/SVirtualWindow.h"

const TCHAR* const UAzosCockpitDisplays::PageTitle = TEXT("AZOS display");

bool UAzosCockpitDisplays::IsPageTitle(const FString& Title, const FString& Page, const FString& Expected)
{
	// groundstation/js/display_page.js names the page after its display once it runs
	return Title.Equals(Expected, ESearchCase::CaseSensitive) || Title.Equals(TEXT("AZOS ") + Page.ToUpper(), ESearchCase::CaseSensitive);
}

namespace
{
	constexpr double RetryS = 5.0;           // a missing or foreign page is asked for again this often
	constexpr double MaxStepS = 0.25;        // the most one frame advances the pages' clock
	constexpr float CheckTimeoutS = 4.0f;    // the page check (HTTP) gives up after this
	constexpr double LoadTimeoutS = 15.0;    // a page still loading after this counts as missing
	constexpr double TitleWaitS = 3.0;       // a loaded page has this long to show the AZOS title
	constexpr double NoPortWarnS = 5.0;      // host up this long without a web server port: say so
	constexpr int32 ReportEvery = 12;        // the same failure logged: the first, then every 12th (a minute)
	constexpr int32 MaxTitleChars = 40;      // of a foreign page's title, in the log
	constexpr int32 MinRateHz = 1;
	constexpr int32 MaxRateHz = 60;
	const TCHAR* const ScreenMaterial = TEXT("M_AzosScreen");
	const TCHAR* const BlankPage = TEXT("about:blank");
	const FName DisplayParam(TEXT("Display"));
	const FName BrightnessParam(TEXT("Brightness"));
}

void UAzosCockpitDisplays::AddScreen(const FString& Page, UMeshComponent* Mesh)
{
	if (Mesh == nullptr)
	{
		return;
	}
	FPage* P = Pages.FindByPredicate([&](const FPage& X) { return X.Page == Page; });
	if (P == nullptr)
	{
		UMaterialInterface* Base = AzosAssets::Generated(ScreenMaterial);
		if (Base == nullptr)
		{
			UE_LOG(LogAzosIG, Warning, TEXT("Cockpit display %s: no %s (run ig/unreal/setup.ps1): the screen keeps the model's picture"), *Page, ScreenMaterial);
			return;
		}
		P = &NewPage(Page, PageSize(Page));
		P->Material = UMaterialInstanceDynamic::Create(Base, this);
		P->Material->SetTextureParameterValue(DisplayParam, P->Target);
		P->Material->SetScalarParameterValue(BrightnessParam, 0.0f);
		Materials.Add(P->Material);
	}
	for (int32 I = 0; I < Mesh->GetNumMaterials(); ++I)
	{
		Mesh->SetMaterial(I, P->Material);
	}
	Mesh->SetCastShadow(false);
	++NumMeshes;
}

UAzosCockpitDisplays::FPage& UAzosCockpitDisplays::NewPage(const FString& Page, FIntPoint Size)
{
	FPage& P = Pages.AddDefaulted_GetRef();
	P.Page = Page;
	P.Size = Size;
	P.Target = NewObject<UTextureRenderTarget2D>(this);
	P.Target->ClearColor = Settings.bTransparent ? FLinearColor::Transparent : FLinearColor::Black;
	const EPixelFormat Format = FSlateApplication::IsInitialized() && FSlateApplication::Get().GetRenderer() != nullptr
									? FSlateApplication::Get().GetRenderer()->GetSlateRecommendedColorFormat()
									: PF_B8G8R8A8;
	P.Target->InitCustomFormat(P.Size.X, P.Size.Y, Format, false); // sRGB, as Slate draws
	Targets.Add(P.Target);
	return P;
}

void UAzosCockpitDisplays::AddPicture(const FString& Page, FIntPoint Size)
{
	if (!Pages.ContainsByPredicate([&](const FPage& X) { return X.Page == Page; }))
	{
		NewPage(Page, Size);
	}
}

UTextureRenderTarget2D* UAzosCockpitDisplays::GetPicture(const FString& Page) const
{
	const FPage* P = Pages.FindByPredicate([&](const FPage& X) { return X.Page == Page; });
	return P != nullptr && P->State == EState::Live && P->bDrawn ? P->Target : nullptr;
}

int32 UAzosCockpitDisplays::NumLive() const
{
	int32 N = 0;
	for (const FPage& P : Pages)
	{
		N += P.State == EState::Live ? 1 : 0;
	}
	return N;
}

FIntPoint UAzosCockpitDisplays::PageSize(const FString& Page) const
{
	if (Settings.Width > 0 && Settings.Height > 0)
	{
		return FIntPoint(Settings.Width, Settings.Height);
	}
	// the pages' own sizes (DISPLAYS.PX in groundstation/js/visual_config.js): drawn 1:1
	return Page == TEXT("pfd") ? FIntPoint(640, 480) : FIntPoint(512, 384);
}

FString UAzosCockpitDisplays::MakeUrl(const FPage& P, const FString& HostIp, int32 Port) const
{
	FString Url = Settings.UrlPattern;
	Url.ReplaceInline(TEXT("{host}"), *HostIp);
	Url.ReplaceInline(TEXT("{port}"), *FString::FromInt(Port));
	Url.ReplaceInline(TEXT("{page}"), *P.Page);
	Url.ReplaceInline(TEXT("{w}"), *FString::FromInt(P.Size.X));
	Url.ReplaceInline(TEXT("{h}"), *FString::FromInt(P.Size.Y));
	return Url;
}

bool UAzosCockpitDisplays::CreateBrowser(FPage& S, const FString& Url)
{
	IWebBrowserSingleton* Browsers = IWebBrowserModule::IsAvailable() || FModuleManager::Get().ModuleExists(TEXT("WebBrowser"))
										 ? IWebBrowserModule::Get().GetSingleton()
										 : nullptr;
	if (Browsers == nullptr)
	{
		if (!bWarnedNoBrowser)
		{
			UE_LOG(LogAzosIG, Warning, TEXT("Cockpit displays: no web browser in this build (WebBrowser module / CEF): screens stay dark"));
			bWarnedNoBrowser = true;
		}
		return false;
	}
	FCreateBrowserWindowSettings W;
	W.InitialURL = Url;
	W.BrowserFrameRate = FMath::Clamp(Settings.RateHz, MinRateHz, MaxRateHz);
	W.BackgroundColor = Settings.bTransparent ? FColor(0, 0, 0, 0) : FColor::Black;
	W.bUseTransparency = Settings.bTransparent;
	W.bShowErrorMessage = false;
	S.Browser = Browsers->CreateBrowserWindow(W);
	if (!S.Browser.IsValid())
	{
		return false;
	}
	*S.LoadError = 0;
	S.Browser->OnDocumentStateChanged().AddLambda(
		[Error = S.LoadError, Weak = TWeakPtr<IWebBrowserWindow>(S.Browser)](EWebBrowserDocumentState State)
		{
			const TSharedPtr<IWebBrowserWindow> B = Weak.Pin();
			if (State == EWebBrowserDocumentState::Error && B.IsValid())
			{
				*Error = B->GetLoadError() != 0 ? B->GetLoadError() : -1;
			}
		});
	const FVector2D Size(S.Size);
	S.Browser->SetViewportSize(S.Size);
	S.View = SNew(SWebBrowserView, S.Browser).ShowErrorMessage(false).BackgroundColor(Settings.bTransparent ? FColor(0, 0, 0, 0) : FColor::Black);
	S.Window = SNew(SVirtualWindow).Size(Size);
	S.Window->SetContent(S.View.ToSharedRef());
	S.Window->Resize(Size);
	S.Renderer = new FWidgetRenderer(false, true);
	S.bPaused = false;
	return true;
}

void UAzosCockpitDisplays::StartCheck(FPage& S, double Now)
{
	// Ask for the page over HTTP first: the browser only opens what is the AZOS display page, not
	// whatever else answers on that port (another local web server, a WSL port forward)
	CancelCheck(S);
	S.Check = MakeShared<FCheck>();
	const TSharedRef<IHttpRequest> R = FHttpModule::Get().CreateRequest();
	R->SetURL(S.Url);
	R->SetVerb(TEXT("GET"));
	R->SetTimeout(CheckTimeoutS);
	R->OnProcessRequestComplete().BindLambda(
		[Check = S.Check, Title = Settings.Title](FHttpRequestPtr, FHttpResponsePtr Response, bool bConnected)
		{
			Check->bDone = true;
			Check->bAnswered = bConnected && Response.IsValid();
			if (Check->bAnswered)
			{
				Check->Code = Response->GetResponseCode();
				Check->bAzosPage = EHttpResponseCodes::IsOk(Check->Code) &&
					Response->GetContentAsString().Contains(FString::Printf(TEXT("<title>%s</title>"), *Title), ESearchCase::CaseSensitive);
			}
		});
	S.Request = R;
	SetState(S, EState::Checking, Now);
	R->ProcessRequest();
}

void UAzosCockpitDisplays::CancelCheck(FPage& S)
{
	if (S.Request.IsValid())
	{
		S.Request->OnProcessRequestComplete().Unbind();
		S.Request->CancelRequest();
		S.Request.Reset();
	}
}

void UAzosCockpitDisplays::Open(FPage& S, double Now)
{
	*S.LoadError = 0;
	S.LoadedAt = -1.0;
	if (S.Browser.IsValid())
	{
		S.Browser->LoadURL(S.Url);
	}
	else if (!CreateBrowser(S, S.Url))
	{
		Fail(S, TEXT("no browser"), Now);
		if (bWarnedNoBrowser)
		{
			S.RetryAt = TNumericLimits<double>::Max();
		}
		return;
	}
	SetState(S, EState::Loading, Now);
}

void UAzosCockpitDisplays::Fail(FPage& S, const FString& Why, double Now)
{
	if (S.Browser.IsValid() && (S.State == EState::Loading || S.State == EState::Live))
	{
		S.Browser->LoadURL(BlankPage); // nothing foreign keeps running behind a dark screen
	}
	SetState(S, EState::Failed, Now);
	S.RetryAt = Now + RetryS;
	if (Why != S.LastWhy || S.Failures % ReportEvery == 0)
	{
		UE_LOG(LogAzosIG, Warning, TEXT("Cockpit display %s: %s at %s: dark, asking again every %.0f s"), *S.Page, *Why, *S.Url, RetryS);
	}
	S.LastWhy = Why;
	++S.Failures;
}

void UAzosCockpitDisplays::SetState(FPage& S, EState State, double Now)
{
	const EState Was = S.State;
	S.State = State;
	S.Since = Now;
	if (S.Material != nullptr)
	{
		S.Material->SetScalarParameterValue(BrightnessParam, State == EState::Live ? Settings.Brightness : 0.0f);
	}
	if (State == EState::Live && Was != EState::Live)
	{
		UE_LOG(LogAzosIG, Display, TEXT("Cockpit display %s: showing %s (%d x %d, %d Hz)"), *S.Page, *S.Url, S.Size.X, S.Size.Y, Settings.RateHz);
		S.bDrawn = false; // shown from its first picture on
		S.Failures = 0;
		S.LastWhy.Reset();
	}
}

void UAzosCockpitDisplays::SetPaused(FPage& S, bool bPaused)
{
	if (S.Browser.IsValid() && S.bPaused != bPaused)
	{
		S.Browser->SetIsDisabled(bPaused); // a hidden browser stops painting
		S.bPaused = bPaused;
	}
}

void UAzosCockpitDisplays::Update(double WallNow, const FString& HostIp, int32 Port, bool bHostUp, bool bVisible)
{
	// the pages' clock: wall time, but a frame that hangs (shader compiles, the browser starting up)
	// counts at most MaxStepS, so a slow start is not taken for a page that never loads
	Clock += LastUpdate > 0.0 ? FMath::Clamp(WallNow - LastUpdate, 0.0, MaxStepS) : 0.0;
	LastUpdate = WallNow;
	const double Now = Clock;
	const bool bHost = Settings.bEnabled && bHostUp && !HostIp.IsEmpty();
	if (bHost && Port <= 0)
	{
		// a simulator older than the System web server component gives no port
		if (NoPortSince < 0.0)
		{
			NoPortSince = Now;
		}
		else if (!bWarnedNoPort && Now - NoPortSince > NoPortWarnS)
		{
			UE_LOG(LogAzosIG, Warning, TEXT("Cockpit displays: the simulator gives no web server port (System web server component, docs/icd/cigi-ig.md): dark; -AzosDisplayPort=<n> sets one"));
			bWarnedNoPort = true;
		}
	}
	else
	{
		NoPortSince = -1.0;
	}
	if (Port > 0 && Port != LastPort)
	{
		UE_LOG(LogAzosIG, Display, TEXT("Cockpit displays: pages from port %d (%s)"), Port, Settings.Port > 0 ? TEXT("set") : TEXT("given by the simulator"));
		LastPort = Port;
	}
	const bool bWanted = bHost && Port > 0;
	for (FPage& S : Pages)
	{
		if (!bWanted)
		{
			if (S.State != EState::Off)
			{
				CancelCheck(S);
				SetState(S, EState::Off, Now);
			}
			SetPaused(S, true);
			continue;
		}
		const FString Url = MakeUrl(S, HostIp, Port);
		if (S.State == EState::Off || Url != S.Url)
		{
			// first time, the host is back, or the page has moved: check it, then load it
			S.Url = Url;
			StartCheck(S, Now);
		}
		if (S.Browser.IsValid())
		{
			SetPaused(S, !bVisible);
			if (bVisible)
			{
				// A browser whose widget missed a tick counts as hidden (FCEFWebBrowserWindow::CheckTickActivity)
				// and stops and restarts painting: with the picture drawn at RateHz, not every frame, say every
				// frame that it is still shown (the size is unchanged, so nothing else happens)
				S.Browser->SetViewportSize(S.Size);
			}
		}
		switch (S.State)
		{
		case EState::Checking:
			if (S.Check->bDone)
			{
				S.Request.Reset();
				if (S.Check->bAzosPage)
				{
					Open(S, Now);
				}
				else if (!S.Check->bAnswered)
				{
					Fail(S, TEXT("no answer"), Now);
				}
				else if (!EHttpResponseCodes::IsOk(S.Check->Code))
				{
					Fail(S, FString::Printf(TEXT("HTTP %d"), S.Check->Code), Now);
				}
				else
				{
					Fail(S, FString::Printf(TEXT("not the page titled \"%s\" (another web server on this port, or an older simulator?)"), *Settings.Title), Now);
				}
			}
			else if (Now - S.Since > CheckTimeoutS + RetryS)
			{
				CancelCheck(S);
				Fail(S, TEXT("no answer"), Now);
			}
			break;
		case EState::Loading:
		case EState::Live:
		{
			const EWebBrowserDocumentState Doc = S.Browser->GetDocumentLoadingState();
			const bool bAzosTitle = IsPageTitle(S.Browser->GetTitle(), S.Page, Settings.Title);
			if (Doc == EWebBrowserDocumentState::Error || *S.LoadError != 0)
			{
				Fail(S, FString::Printf(TEXT("load error %d"), *S.LoadError), Now);
			}
			else if (S.State == EState::Live)
			{
				if (!bAzosTitle)
				{
					Fail(S, TEXT("the page is no longer the AZOS display page"), Now);
				}
			}
			else if (Doc == EWebBrowserDocumentState::Completed && !S.Browser->GetUrl().StartsWith(TEXT("about:")))
			{
				// (a new browser, or one sent to about:blank after a failure, shows that until the page commits)
				S.LoadedAt = S.LoadedAt < 0.0 ? Now : S.LoadedAt;
				if (bAzosTitle)
				{
					SetState(S, EState::Live, Now);
				}
				else if (Now - S.LoadedAt > TitleWaitS)
				{
					Fail(S, FString::Printf(TEXT("not the AZOS display page (title \"%s\")"), *S.Browser->GetTitle().Left(MaxTitleChars)), Now);
				}
			}
			else if (Now - S.Since > LoadTimeoutS)
			{
				Fail(S, FString::Printf(TEXT("no page after %.0f s"), LoadTimeoutS), Now);
			}
			break;
		}
		case EState::Failed:
			if (Now >= S.RetryAt)
			{
				StartCheck(S, Now);
			}
			break;
		default:
			break;
		}
	}

	const double Period = 1.0 / FMath::Clamp(Settings.RateHz, MinRateHz, MaxRateHz);
	if (!bVisible || Now - LastDraw < Period)
	{
		return;
	}
	const float Dt = static_cast<float>(LastDraw > 0.0 ? FMath::Min(Now - LastDraw, 1.0) : Period);
	LastDraw = Now;
	for (FPage& S : Pages)
	{
		if (S.State == EState::Live && S.Renderer != nullptr && S.Window.IsValid())
		{
			S.Renderer->DrawWindow(S.Target, S.Window->GetHittestGrid(), S.Window.ToSharedRef(), 1.0f, FVector2D(S.Size), Dt);
			S.bDrawn = true;
		}
	}
}

void UAzosCockpitDisplays::Shutdown()
{
	for (FPage& S : Pages)
	{
		CancelCheck(S);
		if (S.Renderer != nullptr)
		{
			BeginCleanup(S.Renderer); // freed after the render thread is done with it
			S.Renderer = nullptr;
		}
		if (S.Window.IsValid())
		{
			S.Window->SetContent(SNullWidget::NullWidget);
		}
		S.Window.Reset();
		S.View.Reset();
		if (S.Browser.IsValid())
		{
			S.Browser->CloseBrowser(true);
			S.Browser.Reset();
		}
		S.State = EState::Off;
	}
}

void UAzosCockpitDisplays::BeginDestroy()
{
	Shutdown();
	Super::BeginDestroy();
}
