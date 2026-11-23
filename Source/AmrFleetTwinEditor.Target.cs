using UnrealBuildTool;

public class AmrFleetTwinEditorTarget : TargetRules
{
	public AmrFleetTwinEditorTarget(TargetInfo Target) : base(Target)
	{
		Type = TargetType.Editor;
		DefaultBuildSettings = BuildSettingsVersion.Latest;
		IncludeOrderVersion = EngineIncludeOrderVersion.Latest;
		ExtraModuleNames.Add("AmrFleetTwin");
	}
}
