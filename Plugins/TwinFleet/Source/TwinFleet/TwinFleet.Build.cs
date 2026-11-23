using UnrealBuildTool;

public class TwinFleet : ModuleRules
{
	public TwinFleet(ReadOnlyTargetRules Target) : base(Target)
	{
		PCHUsage = PCHUsageMode.UseExplicitOrSharedPCHs;

		PublicDependencyModuleNames.AddRange(new string[]
		{
			"Core",
			"CoreUObject",
			"Engine",
			"MQTTCore",
			"TwinBridge",
			"TwinCommon",
			"TwinSensors",
			"TwinVehicle"
		});

		PrivateDependencyModuleNames.AddRange(new string[]
		{
			"Json"
		});
	}
}
