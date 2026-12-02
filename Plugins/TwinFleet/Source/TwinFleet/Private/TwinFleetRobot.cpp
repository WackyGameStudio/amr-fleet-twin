#include "TwinFleetRobot.h"

#include "Dom/JsonObject.h"
#include "Misc/FileHelper.h"
#include "TwinJson.h"

bool FTwinRobotSpec::Parse(const FString& Text, const FString& SourceName, FTwinRobotSpec& Out, FString& OutErrors)
{
	FTwinJsonReader R(SourceName);
	const TSharedPtr<FJsonObject> Root = R.ParseString(Text);
	if (!Root.IsValid())
	{
		OutErrors = R.ErrorSummary();
		return false;
	}
	FTwinRobotSpec Spec;
	R.Header(Root, TEXT("amrtwin-robot"), 1);
	Spec.Id = R.String(Root, TEXT("id"), TEXT("$"));
	Spec.Capability = R.String(Root, TEXT("capability"), TEXT("$"), TEXT("tote"));
	const TSharedPtr<FJsonObject> Footprint = R.Object(Root, TEXT("footprint"), TEXT("$"));
	Spec.Length = R.Positive(Footprint, TEXT("length"), TEXT("$.footprint"));
	Spec.Width = R.Positive(Footprint, TEXT("width"), TEXT("$.footprint"));
	Spec.Height = R.Positive(Footprint, TEXT("height"), TEXT("$.footprint"), Spec.Height);
	Spec.Dynamics.ReadJson(R, R.Object(Root, TEXT("dynamics"), TEXT("$")), TEXT("$.dynamics"));
	if (R.Has(Root, TEXT("follower")))
	{
		Spec.Follower.ReadJson(R, R.Object(Root, TEXT("follower"), TEXT("$")), TEXT("$.follower"));
	}
	if (R.Has(Root, TEXT("safety")))
	{
		Spec.Safety.ReadJson(R, R.Object(Root, TEXT("safety"), TEXT("$")), TEXT("$.safety"));
	}
	if (R.Has(Root, TEXT("battery")))
	{
		const TSharedPtr<FJsonObject> Bat = R.Object(Root, TEXT("battery"), TEXT("$"));
		Spec.Battery.CapacityWh = R.Positive(Bat, TEXT("capacity_wh"), TEXT("$.battery"), Spec.Battery.CapacityWh);
		Spec.Battery.DrainIdleW = R.Number(Bat, TEXT("drain_idle_w"), TEXT("$.battery"), Spec.Battery.DrainIdleW);
		Spec.Battery.DrainDriveW = R.Number(Bat, TEXT("drain_drive_w"), TEXT("$.battery"), Spec.Battery.DrainDriveW);
		Spec.Battery.DrainLoadedW = R.Number(Bat, TEXT("drain_loaded_w"), TEXT("$.battery"), Spec.Battery.DrainLoadedW);
		Spec.Battery.ChargePowerW = R.Positive(Bat, TEXT("charge_power_w"), TEXT("$.battery"), Spec.Battery.ChargePowerW);
		Spec.Battery.CriticalSoc = R.Number(Bat, TEXT("critical_soc"), TEXT("$.battery"), Spec.Battery.CriticalSoc);
		Spec.Battery.OpportunitySoc = R.Number(Bat, TEXT("opportunity_soc"), TEXT("$.battery"), Spec.Battery.OpportunitySoc);
		Spec.Battery.ResumeSoc = R.Number(Bat, TEXT("resume_soc"), TEXT("$.battery"), Spec.Battery.ResumeSoc);
	}
	if (R.HasErrors())
	{
		OutErrors = R.ErrorSummary();
		return false;
	}
	Out = MoveTemp(Spec);
	return true;
}

bool FTwinRobotSpec::LoadFile(const FString& Path, FTwinRobotSpec& Out, FString& OutErrors)
{
	FString Text;
	if (!FFileHelper::LoadFileToString(Text, *Path))
	{
		OutErrors = FString::Printf(TEXT("%s: cannot read file"), *Path);
		return false;
	}
	return Parse(Text, Path, Out, OutErrors);
}

const TCHAR* LexToString(ETwinRobotActivity Activity)
{
	switch (Activity)
	{
	case ETwinRobotActivity::Travel: return TEXT("travel");
	case ETwinRobotActivity::Work: return TEXT("work");
	case ETwinRobotActivity::Return: return TEXT("return");
	case ETwinRobotActivity::Recover: return TEXT("recover");
	case ETwinRobotActivity::Charge: return TEXT("charge");
	case ETwinRobotActivity::Paused: return TEXT("paused");
	case ETwinRobotActivity::Fault: return TEXT("fault");
	default: return TEXT("idle");
	}
}
