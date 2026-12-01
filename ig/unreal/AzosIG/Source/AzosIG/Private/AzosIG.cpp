// AZOS image generator module.
#include "AzosIG.h"

#include "AzosLogRedaction.h"
#include "Modules/ModuleManager.h"

namespace
{
	class FAzosIGModule final : public FDefaultGameModuleImpl
	{
	public:
		// the log devices go back to the engine before this module's code can go away
		virtual void ShutdownModule() override { AzosLogRedaction::Uninstall(); }
	};
}

IMPLEMENT_PRIMARY_GAME_MODULE(FAzosIGModule, AzosIG, "AzosIG");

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
