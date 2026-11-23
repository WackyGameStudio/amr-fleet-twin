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
	default: return TEXT("idle");
	}
}
