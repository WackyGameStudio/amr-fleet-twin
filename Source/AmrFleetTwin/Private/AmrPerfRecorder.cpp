#include "AmrPerfRecorder.h"

#include "AmrFleetTwin.h"
#include "Algo/Accumulate.h"
#include "RHI.h"
#include "Dom/JsonObject.h"
#include "DynamicRHI.h"
#include "Engine/Engine.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "HAL/IConsoleManager.h"
#include "HAL/PlatformMisc.h"
#include "Misc/CommandLine.h"
#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "Policies/PrettyJsonPrintPolicy.h"
#include "RenderTimer.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "TwinFleetSubsystem.h"
#include "UnrealClient.h"

namespace
{
	double Round3(double Value)
	{
		return FMath::RoundToDouble(Value * 1000.0) / 1000.0;
	}

	TSharedRef<FJsonObject> Summary(TArray<float> Values)
	{
		TSharedRef<FJsonObject> Object = MakeShared<FJsonObject>();
		Object->SetNumberField(TEXT("n"), Values.Num());
		if (Values.Num() == 0)
		{
			return Object;
		}
		double Sum = 0.0;
		for (const float Value : Values)
		{
			Sum += Value;
		}
		Values.Sort();
		auto Percentile = [&Values](double Q) { return Values[FMath::Clamp(FMath::RoundToInt32(Q * (Values.Num() - 1)), 0, Values.Num() - 1)]; };
		Object->SetNumberField(TEXT("mean"), Round3(Sum / Values.Num()));
		Object->SetNumberField(TEXT("p50"), Round3(Percentile(0.50)));
		Object->SetNumberField(TEXT("p95"), Round3(Percentile(0.95)));
		Object->SetNumberField(TEXT("p99"), Round3(Percentile(0.99)));
		Object->SetNumberField(TEXT("max"), Round3(Values.Last()));
		return Object;
	}

	void SetCVar(const TCHAR* Name, int32 Value)
	{
		if (IConsoleVariable* Variable = IConsoleManager::Get().FindConsoleVariable(Name))
		{
			Variable->Set(Value, ECVF_SetByCode);
		}
	}
}

bool FAmrPerfRecorder::Configure()
{
	const TCHAR* Cmd = FCommandLine::Get();
	if (!FParse::Value(Cmd, TEXT("AmrPerf="), RecordSeconds) || RecordSeconds <= 0.0)
	{
		RecordSeconds = 0.0;
		return false;
	}
	FParse::Value(Cmd, TEXT("AmrPerfWarmup="), WarmupSeconds);
	OutPath = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("Perf"), TEXT("perf.json"));
	FParse::Value(Cmd, TEXT("AmrPerfOut="), OutPath);
	OutPath = FPaths::ConvertRelativePathToFull(OutPath);
	SetCVar(TEXT("t.MaxFPS"), 0);
	SetCVar(TEXT("r.VSync"), 0);
	if (GEngine)
	{
		GEngine->bSmoothFrameRate = false;
		GEngine->bUseFixedFrameRate = false;
	}
	UE_LOG(LogAmrFleetTwin, Log, TEXT("Performance run: %.0f s after %.0f s warm-up -> %s"), RecordSeconds, WarmupSeconds, *OutPath);
	return true;
}

bool FAmrPerfRecorder::Tick(const UWorld& World, const UTwinFleetSubsystem* Fleet, float DeltaSeconds)
{
	if (!IsActive())
	{
		return false;
	}
	const double Now = World.GetTimeSeconds();
	if (!bStarted)
	{
		if (Now < WarmupSeconds)
		{
			return false;
		}
		bStarted = true;
		StartGameTime = Now;
		StartWall = FPlatformTime::Seconds();
		StartSimTime = Fleet ? Fleet->GetSimTime() : 0.0;
		StartOrdersDone = Fleet ? Fleet->GetSim().GetKpi().OrdersDone : 0;
		return false;
	}
	FrameMs.Add(DeltaSeconds * 1000.0);
	GameMs.Add(FPlatformTime::ToMilliseconds(GGameThreadTime));
	RenderMs.Add(FPlatformTime::ToMilliseconds(GRenderThreadTime));
	GpuMs.Add(FPlatformTime::ToMilliseconds(RHIGetGPUFrameCycles()));
	if (Fleet)
	{
		const FTwinFleetTickTiming& Timing = Fleet->GetLastTickTiming();
		LinkMs.Add(Timing.LinkMs);
		SimMs.Add(Timing.SimMs);
		VisualsMs.Add(Timing.VisualsMs);
		DebugMs.Add(Timing.DebugMs);
		Steps.Add(Timing.Steps);
	}
	if (Now - StartGameTime < RecordSeconds)
	{
		return false;
	}
	bDone = true;
	Write(World, Fleet);
	return true;
}

void FAmrPerfRecorder::Write(const UWorld& World, const UTwinFleetSubsystem* Fleet) const
{
	TSharedRef<FJsonObject> Root = MakeShared<FJsonObject>();
	Root->SetStringField(TEXT("format"), TEXT("amrtwin-perf"));
	Root->SetNumberField(TEXT("format_version"), 1);
	Root->SetStringField(TEXT("created_utc"), FDateTime::UtcNow().ToIso8601());
	// Paths relative to the project: reports are committed and must not carry the local user folder.
	FString CommandLine = FCommandLine::Get();
	FString ProjectDir = FPaths::ConvertRelativePathToFull(FPaths::ProjectDir());
	CommandLine.ReplaceInline(*ProjectDir, TEXT(""), ESearchCase::IgnoreCase);
	ProjectDir.ReplaceInline(TEXT("/"), TEXT("\\"));
	CommandLine.ReplaceInline(*ProjectDir, TEXT(""), ESearchCase::IgnoreCase);
	Root->SetStringField(TEXT("command_line"), CommandLine);
	Root->SetStringField(TEXT("gpu"), GRHIAdapterName);
	Root->SetStringField(TEXT("rhi"), GDynamicRHI ? GDynamicRHI->GetName() : TEXT("none"));
	FIntPoint Size(0, 0);
	if (World.GetGameViewport() && World.GetGameViewport()->Viewport)
	{
		Size = World.GetGameViewport()->Viewport->GetSizeXY();
	}
	Root->SetNumberField(TEXT("width"), Size.X);
	Root->SetNumberField(TEXT("height"), Size.Y);
	Root->SetNumberField(TEXT("record_s"), Round3(FPlatformTime::Seconds() - StartWall));
	if (Fleet && Fleet->IsReady())
	{
		const FTwinFleetSim& Sim = Fleet->GetSim();
		Root->SetStringField(TEXT("layout"), Sim.GetLayout().Id);
		Root->SetNumberField(TEXT("robots"), Sim.GetRobots().Num());
		Root->SetNumberField(TEXT("workers"), Sim.GetWorkers().Num());
		Root->SetBoolField(TEXT("traffic"), Sim.GetTraffic().IsEnabled());
		Root->SetStringField(TEXT("safety"), LexToString(Sim.GetConfig().SafetyMode));
		Root->SetNumberField(TEXT("time_scale"), Fleet->TimeScale);
		Root->SetBoolField(TEXT("draw_paths"), Fleet->bDrawPaths);
		Root->SetNumberField(TEXT("sim_s"), Round3(Sim.GetSimTime() - StartSimTime));
		Root->SetNumberField(TEXT("orders_done"), Sim.GetKpi().OrdersDone - StartOrdersDone);
	}
	TSharedRef<FJsonObject> Frames = MakeShared<FJsonObject>();
	Frames->SetObjectField(TEXT("frame_ms"), Summary(FrameMs.Values));
	Frames->SetObjectField(TEXT("game_ms"), Summary(GameMs.Values));
	Frames->SetObjectField(TEXT("render_ms"), Summary(RenderMs.Values));
	Frames->SetObjectField(TEXT("gpu_ms"), Summary(GpuMs.Values));
	Root->SetObjectField(TEXT("frames"), Frames);
	TSharedRef<FJsonObject> FleetTick = MakeShared<FJsonObject>();
	FleetTick->SetObjectField(TEXT("link_ms"), Summary(LinkMs.Values));
	FleetTick->SetObjectField(TEXT("sim_ms"), Summary(SimMs.Values));
	FleetTick->SetObjectField(TEXT("visuals_ms"), Summary(VisualsMs.Values));
	FleetTick->SetObjectField(TEXT("debug_draw_ms"), Summary(DebugMs.Values));
	FleetTick->SetObjectField(TEXT("steps"), Summary(Steps.Values));
	Root->SetObjectField(TEXT("fleet_tick"), FleetTick);

	FString Text;
	const TSharedRef<TJsonWriter<TCHAR, TPrettyJsonPrintPolicy<TCHAR>>> Writer = TJsonWriterFactory<TCHAR, TPrettyJsonPrintPolicy<TCHAR>>::Create(&Text);
	FJsonSerializer::Serialize(Root, Writer);
	const bool bSaved = FFileHelper::SaveStringToFile(Text + TEXT("\n"), *OutPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
	UE_LOG(LogAmrFleetTwin, Log, TEXT("Performance report %s: %s (%d frames, mean %.2f ms)"), *OutPath, bSaved ? TEXT("saved") : TEXT("FAILED"),
		FrameMs.Values.Num(), FrameMs.Values.Num() > 0 ? Algo::Accumulate(FrameMs.Values, 0.0) / FrameMs.Values.Num() : 0.0);
}
