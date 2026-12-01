// AZOS image generator: editor target (ig/unreal/setup.ps1 builds it to run the asset generator).
using UnrealBuildTool;

public class AzosIGEditorTarget : TargetRules
{
	public AzosIGEditorTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Editor;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("AzosIG");
	}
}
