// AZOS image generator module.
using UnrealBuildTool;

public class AzosIG : ModuleRules
{
	public AzosIG(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;
		bUseUnity = false; // every file keeps its own file-local constants
		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core",
			"CoreUObject",
			"Engine",
			"InputCore",
			"ImageCore",
			"Sockets",
			"Networking",
			"Json",
			"HTTP",
			"ProceduralMeshComponent",
			"CesiumRuntime",
			"AudioMixer",
			// live cockpit displays: off-screen browsers (CEF) drawn into render targets
			"WebBrowser",
			"Slate",
			"SlateCore",
			"UMG",
			"RenderCore",
		});
		// The CIGI codec is plain C++ (also built stand-alone by ig/unreal/tests).
		PrivateIncludePaths.Add(System.IO.Path.Combine(ModuleDirectory, "Private", "Cigi"));
	}
}
