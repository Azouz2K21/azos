// Materials and meshes of the image generator. See AzosAssets.h.
#include "AzosAssets.h"

#include "AzosIG.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "Materials/MaterialInterface.h"

namespace
{
	const TCHAR* const GeneratedRoot = TEXT("/Game/AzosIG/Materials/");
	const TCHAR* const BasicShapeMaterialPath = TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial");

	TSet<FString>& MissingReported()
	{
		static TSet<FString> Set;
		return Set;
	}
}

UMaterialInterface* AzosAssets::Generated(const TCHAR* Name)
{
	const FString Path = FString::Printf(TEXT("%s%s.%s"), GeneratedRoot, Name, Name);
	UMaterialInterface* M = LoadObject<UMaterialInterface>(nullptr, *Path, nullptr, LOAD_NoWarn | LOAD_Quiet);
	if (M == nullptr && !MissingReported().Contains(Path))
	{
		MissingReported().Add(Path);
		UE_LOG(LogAzosIG, Warning, TEXT("Material %s not found: run ig/unreal/setup.ps1 (Scripts/generate_assets.py); using a stand-in"), *Path);
	}
	return M;
}

UStaticMesh* AzosAssets::EngineMesh(const TCHAR* Path)
{
	UStaticMesh* M = LoadObject<UStaticMesh>(nullptr, Path, nullptr, LOAD_NoWarn | LOAD_Quiet);
	if (M == nullptr)
	{
		UE_LOG(LogAzosIG, Warning, TEXT("Engine mesh %s not found"), Path);
	}
	return M;
}

UMaterialInstanceDynamic* AzosAssets::Paint(UObject* Outer, const FLinearColor& Color, float Roughness, float Metallic)
{
	UMaterialInterface* Base = Generated(TEXT("M_AzosPaint"));
	if (Base == nullptr)
	{
		Base = LoadObject<UMaterialInterface>(nullptr, BasicShapeMaterialPath, nullptr, LOAD_NoWarn | LOAD_Quiet);
	}
	if (Base == nullptr)
	{
		return nullptr;
	}
	UMaterialInstanceDynamic* D = UMaterialInstanceDynamic::Create(Base, Outer);
	D->SetVectorParameterValue(TEXT("Color"), Color);
	D->SetScalarParameterValue(TEXT("Roughness"), Roughness);
	D->SetScalarParameterValue(TEXT("Metallic"), Metallic);
	return D;
}

UMaterialInstanceDynamic* AzosAssets::Glass(UObject* Outer)
{
	if (UMaterialInterface* Base = Generated(TEXT("M_AzosGlass")))
	{
		return UMaterialInstanceDynamic::Create(Base, Outer);
	}
	return Paint(Outer, FLinearColor(0.02f, 0.03f, 0.035f), 0.1f, 0.0f);
}

UMaterialInstanceDynamic* AzosAssets::Emissive(UObject* Outer, const FLinearColor& Color, float Intensity)
{
	UMaterialInterface* Base = Generated(TEXT("M_AzosEmissive"));
	if (Base == nullptr)
	{
		return nullptr;
	}
	UMaterialInstanceDynamic* D = UMaterialInstanceDynamic::Create(Base, Outer);
	D->SetVectorParameterValue(TEXT("Color"), Color);
	D->SetScalarParameterValue(TEXT("Intensity"), Intensity);
	return D;
}

UMaterialInstanceDynamic* AzosAssets::Overlay(UObject* Outer, const FLinearColor& Color, float Intensity)
{
	if (UMaterialInterface* Base = Generated(TEXT("M_AzosOverlay")))
	{
		UMaterialInstanceDynamic* D = UMaterialInstanceDynamic::Create(Base, Outer);
		D->SetVectorParameterValue(TEXT("Color"), Color);
		D->SetScalarParameterValue(TEXT("Intensity"), Intensity);
		return D;
	}
	// an older Content folder (Scripts/generate_assets.py not run again): a glow bright enough by day
	constexpr float GlowWithoutOverlay = 20.0f;
	UMaterialInstanceDynamic* D = Emissive(Outer, Color, Intensity * GlowWithoutOverlay);
	return D != nullptr ? D : Paint(Outer, Color);
}

UMaterialInstanceDynamic* AzosAssets::Effect(UObject* Outer, const TCHAR* Name)
{
	UMaterialInterface* Base = Generated(Name);
	return Base != nullptr ? UMaterialInstanceDynamic::Create(Base, Outer) : nullptr;
}
