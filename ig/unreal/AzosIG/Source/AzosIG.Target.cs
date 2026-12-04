// AZOS image generator: game target (packaged with ig/unreal/build.ps1).
using UnrealBuildTool;

public class AzosIGTarget : TargetRules
{
	public AzosIGTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Game;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("AzosIG");
	}
}
