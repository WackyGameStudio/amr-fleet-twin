using UnrealBuildTool;

public class AmrFleetTwinTarget : TargetRules
{
	public AmrFleetTwinTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Game;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("AmrFleetTwin");
	}
}
