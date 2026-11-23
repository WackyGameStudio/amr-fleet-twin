using UnrealBuildTool;

public class AmrFleetTwin : ModuleRules
{
	public AmrFleetTwin(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core",
			"CoreUObject",
			"Engine",
			"InputCore",
			"TwinCommon",
			"TwinFleet",
			"TwinVehicle"
		});

		PrivateDependencyModuleNames.AddRange(new string[]
		{
			"ImageCore",
			"Json",
			"RenderCore",
			"RHI",
			"Slate",
			"SlateCore",
			"UMG"
		});
	}
}
