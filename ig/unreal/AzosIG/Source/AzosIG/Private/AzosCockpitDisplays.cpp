// See AzosCockpitDisplays.h.
#include "AzosCockpitDisplays.h"

#include "AzosAssets.h"
#include "AzosIG.h"
#include "Components/MeshComponent.h"
#include "Engine/TextureRenderTarget2D.h"
#include "Framework/Application/SlateApplication.h"
#include "IWebBrowserSingleton.h"
#include "IWebBrowserWindow.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "RenderDeferredCleanup.h"
#include "Rendering/SlateRenderer.h"
#include "SWebBrowserView.h"
#include "Slate/WidgetRenderer.h"
#include "WebBrowserModule.h"
#include "Widgets/SVirtualWindow.h"

namespace
{
	constexpr double RetryS = 5.0;           // a missing page is asked for again this often
	constexpr double LoadTimeoutS = 15.0;    // a page still loading after this counts as missing
	constexpr int32 ReportEvery = 12;        // failures logged: the first, then every 12th (a minute)
	constexpr int32 MinRateHz = 1;
	constexpr int32 MaxRateHz = 60;
	const TCHAR* const ScreenMaterial = TEXT("M_AzosScreen");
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
		P = &Pages.AddDefaulted_GetRef();
		P->Page = Page;
		P->Size = PageSize(Page);
		P->Target = NewObject<UTextureRenderTarget2D>(this);
		P->Target->ClearColor = FLinearColor::Black;
		const EPixelFormat Format = FSlateApplication::IsInitialized() && FSlateApplication::Get().GetRenderer() != nullptr
										? FSlateApplication::Get().GetRenderer()->GetSlateRecommendedColorFormat()
										: PF_B8G8R8A8;
		P->Target->InitCustomFormat(P->Size.X, P->Size.Y, Format, false); // sRGB, as Slate draws
		Targets.Add(P->Target);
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

FString UAzosCockpitDisplays::MakeUrl(const FPage& P, const FString& HostIp) const
{
	FString Url = Settings.UrlPattern;
	Url.ReplaceInline(TEXT("{host}"), *HostIp);
	Url.ReplaceInline(TEXT("{port}"), *FString::FromInt(Settings.Port));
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
	W.BackgroundColor = FColor::Black;
	W.bUseTransparency = false;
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
	S.View = SNew(SWebBrowserView, S.Browser).ShowErrorMessage(false).BackgroundColor(FColor::Black);
	S.Window = SNew(SVirtualWindow).Size(Size);
	S.Window->SetContent(S.View.ToSharedRef());
	S.Window->Resize(Size);
	S.Renderer = new FWidgetRenderer(false, true);
	S.Url = Url;
	S.bPaused = false;
	return true;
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
		S.Failures = 0;
	}
	else if (State == EState::Failed)
	{
		S.RetryAt = Now + RetryS;
		if (S.Failures++ % ReportEvery == 0)
		{
			UE_LOG(LogAzosIG, Warning, TEXT("Cockpit display %s: no page at %s (error %d): dark, asking again every %.0f s (simulator running? web server on port %d?)"),
				*S.Page, *S.Url, *S.LoadError, RetryS, Settings.Port);
		}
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

void UAzosCockpitDisplays::Update(double Now, const FString& HostIp, bool bHostUp, bool bVisible)
{
	const bool bWanted = Settings.bEnabled && bHostUp && !HostIp.IsEmpty();
	for (FPage& S : Pages)
	{
		if (!bWanted)
		{
			if (S.State != EState::Off)
			{
				SetState(S, EState::Off, Now);
			}
			SetPaused(S, true);
			continue;
		}
		const FString Url = MakeUrl(S, HostIp);
		if (!S.Browser.IsValid())
		{
			if (Now >= S.RetryAt)
			{
				if (CreateBrowser(S, Url))
				{
					SetState(S, EState::Loading, Now);
				}
				else
				{
					S.RetryAt = bWarnedNoBrowser ? TNumericLimits<double>::Max() : Now + RetryS;
				}
			}
			continue;
		}
		if (S.State == EState::Off || Url != S.Url)
		{
			// the host is back (or moved): ask for the page again
			S.Url = Url;
			*S.LoadError = 0;
			S.Browser->LoadURL(Url);
			SetState(S, EState::Loading, Now);
		}
		SetPaused(S, !bVisible);
		if (bVisible)
		{
			// A browser whose widget missed a tick counts as hidden (FCEFWebBrowserWindow::CheckTickActivity)
			// and stops and restarts painting: with the picture drawn at RateHz, not every frame, say every
			// frame that it is still shown (the size is unchanged, so nothing else happens)
			S.Browser->SetViewportSize(S.Size);
		}
		const EWebBrowserDocumentState Doc = S.Browser->GetDocumentLoadingState();
		const bool bError = Doc == EWebBrowserDocumentState::Error || *S.LoadError != 0;
		switch (S.State)
		{
		case EState::Loading:
			if (bError || Now - S.Since > LoadTimeoutS)
			{
				SetState(S, EState::Failed, Now);
			}
			else if (Doc == EWebBrowserDocumentState::Completed)
			{
				SetState(S, EState::Live, Now);
			}
			break;
		case EState::Live:
			if (bError)
			{
				SetState(S, EState::Failed, Now);
			}
			break;
		case EState::Failed:
			if (Now >= S.RetryAt)
			{
				*S.LoadError = 0;
				S.Browser->LoadURL(Url);
				SetState(S, EState::Loading, Now);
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
		}
	}
}

void UAzosCockpitDisplays::Shutdown()
{
	for (FPage& S : Pages)
	{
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
