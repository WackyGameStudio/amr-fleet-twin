#include "TwinFleetSimCommandlet.h"

#include "HAL/PlatformTime.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "TwinFleetModule.h"
#include "TwinFleetScenario.h"
#include "TwinFleetSim.h"
#include "TwinJson.h"

namespace
{
	bool RunScenario(const FTwinScenario& Scenario, const FString& OutPath, bool bProgress)
	{
		FTwinFleetSim Sim;
		FString Error;
		if (!Scenario.Instantiate(Sim, Error))
		{
			UE_LOG(LogTwinFleet, Error, TEXT("%s: setup failed:\n%s"), *Scenario.Id, *Error);
			return false;
		}
		const int64 TotalSteps = FMath::CeilToInt64(Scenario.DurationSeconds / Sim.GetStepSeconds());
		const int64 Chunk = FMath::Max<int64>(1, FMath::CeilToInt64(600.0 / Sim.GetStepSeconds()));
		const double Start = FPlatformTime::Seconds();
		for (int64 Done = 0; Done < TotalSteps;)
		{
			const int32 Steps = static_cast<int32>(FMath::Min(Chunk, TotalSteps - Done));
			Sim.StepN(Steps);
			Done += Steps;
			if (bProgress)
			{
				const FTwinFleetKpi& Kpi = Sim.GetKpi();
				UE_LOG(LogTwinFleet, Display, TEXT("t=%6.0f s  done %4d  queued %3d  deadlocks %3d  protective stops %4d  interventions %3d  collisions %3d"),
					Sim.GetSimTime(), Kpi.OrdersDone, Sim.NumQueued(), Kpi.Deadlocks, Kpi.ProtectiveStops, Kpi.Interventions, Kpi.Collisions);
			}
		}
		const double Wall = FPlatformTime::Seconds() - Start;

		FString Resolved;
		if (!OutPath.IsEmpty())
		{
			Resolved = TwinPaths::ResolveProjectPath(OutPath);
			if (!FFileHelper::SaveStringToFile(Sim.KpiJson(), *Resolved, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM))
			{
				UE_LOG(LogTwinFleet, Error, TEXT("Cannot write %s"), *Resolved);
				return false;
			}
		}
		const FTwinFleetKpi& Kpi = Sim.GetKpi();
		const int32 Num = Sim.GetRobots().Num();
		const double RobotSeconds = Kpi.MeasuredSeconds * Num;
		const double Lost = Kpi.TrafficWaitSeconds + Kpi.ProtectiveSeconds + Kpi.RecoverSeconds;
		UE_LOG(LogTwinFleet, Display, TEXT("TwinFleetSim %s %s robots=%d traffic=%s safety=%s seed=%d: %.1f orders/h, wait %.1f%%, productive %.1f%%, deadlocks %d (unresolved %d), protective stops %d, interventions %d, collisions %d, hash %s, %.0f s sim in %.2f s wall%s%s"),
			*Scenario.Id, *Sim.GetLayout().Id, Num, Sim.GetTraffic().IsEnabled() ? TEXT("on") : TEXT("off"), LexToString(Sim.GetConfig().SafetyMode),
			Sim.GetConfig().Seed, Kpi.MeasuredSeconds > 0.0 ? Kpi.OrdersDone / (Kpi.MeasuredSeconds / 3600.0) : 0.0,
			RobotSeconds > 0.0 ? 100.0 * Kpi.TrafficWaitSeconds / RobotSeconds : 0.0,
			RobotSeconds > 0.0 ? 100.0 * (Kpi.BusySeconds - Lost) / RobotSeconds : 0.0,
			Kpi.Deadlocks, Kpi.DeadlocksUnresolved, Kpi.ProtectiveStops, Kpi.Interventions, Kpi.Collisions, *Sim.TrajectoryHash(),
			Sim.GetSimTime(), Wall, Resolved.IsEmpty() ? TEXT("") : TEXT(" -> "), *Resolved);
		return true;
	}
}

UTwinFleetSimCommandlet::UTwinFleetSimCommandlet()
{
	IsClient = false;
	IsServer = false;
	IsEditor = true;
	LogToConsole = true;
}

int32 UTwinFleetSimCommandlet::Main(const FString& Params)
{
	const TCHAR* Cmd = *Params;
	FString BatchPath;
	if (FParse::Value(Cmd, TEXT("Batch="), BatchPath))
	{
		FTwinJsonReader R(BatchPath);
		const TSharedPtr<FJsonObject> Root = R.LoadFile(TwinPaths::ResolveProjectPath(BatchPath));
		const TArray<TSharedPtr<FJsonValue>> Runs = Root.IsValid() ? R.Array(Root, TEXT("runs"), TEXT("$")) : TArray<TSharedPtr<FJsonValue>>();
		if (R.HasErrors())
		{
			UE_LOG(LogTwinFleet, Error, TEXT("Batch file:\n%s"), *R.ErrorSummary());
			return 1;
		}
		int32 Failed = 0;
		const double Start = FPlatformTime::Seconds();
		for (int32 Index = 0; Index < Runs.Num(); ++Index)
		{
			const FString Where = FString::Printf(TEXT("$.runs[%d]"), Index);
			const TSharedPtr<FJsonObject> Run = R.AsObject(Runs[Index], Where);
			const FString ScenarioPath = Run.IsValid() ? R.String(Run, TEXT("scenario"), Where) : FString();
			const FString OutPath = Run.IsValid() ? R.String(Run, TEXT("out"), Where) : FString();
			FTwinScenario Scenario;
			FString Error;
			if (R.HasErrors() || !FTwinScenario::LoadFile(ScenarioPath, Scenario, Error))
			{
				UE_LOG(LogTwinFleet, Error, TEXT("Run %d: %s%s"), Index, *R.ErrorSummary(), *Error);
				++Failed;
				continue;
			}
			Failed += RunScenario(Scenario, OutPath, false) ? 0 : 1;
		}
		UE_LOG(LogTwinFleet, Display, TEXT("TwinFleetSim batch: %d run(s), %d failed, %.1f s wall"), Runs.Num(), Failed, FPlatformTime::Seconds() - Start);
		return Failed == 0 ? 0 : 1;
	}

	FTwinScenario Scenario;
	FString ScenarioPath;
	FString Error;
	if (FParse::Value(Cmd, TEXT("Scenario="), ScenarioPath) && !FTwinScenario::LoadFile(ScenarioPath, Scenario, Error))
	{
		UE_LOG(LogTwinFleet, Error, TEXT("Scenario:\n%s"), *Error);
		return 1;
	}
	if (ScenarioPath.IsEmpty())
	{
		Scenario.Id = TEXT("cli");
	}
	if (!Scenario.ApplyCommandLine(Cmd, TEXT(""), Error))
	{
		UE_LOG(LogTwinFleet, Error, TEXT("%s"), *Error);
		return 1;
	}
	FString OutPath;
	FParse::Value(Cmd, TEXT("Out="), OutPath);
	return RunScenario(Scenario, OutPath, true) ? 0 : 1;
}
