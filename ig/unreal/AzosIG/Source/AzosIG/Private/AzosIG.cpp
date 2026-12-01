// AZOS image generator module.
#include "AzosIG.h"

#include "Modules/ModuleManager.h"

IMPLEMENT_PRIMARY_GAME_MODULE(FDefaultGameModuleImpl, AzosIG, "AzosIG");

DEFINE_LOG_CATEGORY(LogAzosIG);

const TCHAR* AzosIG::ViewName(EView View)
{
	switch (View)
	{
	case EView::Cockpit: return TEXT("cockpit");
	case EView::Chase: return TEXT("chase");
	case EView::Orbit: return TEXT("orbit");
	case EView::Tower: return TEXT("tower");
	case EView::Free: return TEXT("free");
	default: return TEXT("?");
	}
}
