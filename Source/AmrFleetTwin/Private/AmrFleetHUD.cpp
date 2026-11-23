#include "AmrFleetHUD.h"

#include "AmrControlPanel.h"
#include "AmrFleetGameMode.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"
#include "Engine/World.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "TwinFleetSubsystem.h"

void AAmrFleetHUD::BeginPlay()
{
	Super::BeginPlay();
	if (FParse::Param(FCommandLine::Get(), TEXT("AmrNoHUD")))
	{
		return;
	}
	bShowOverlay = FParse::Param(FCommandLine::Get(), TEXT("AmrTextHUD"));
	if (!bShowOverlay && GetOwningPlayerController())
	{
		Panel = CreateWidget<UAmrControlPanel>(GetOwningPlayerController(), UAmrControlPanel::StaticClass());
		Panel->AddToViewport();
	}
}

void AAmrFleetHUD::TogglePanel()
{
	if (Panel)
	{
		Panel->SetVisibility(Panel->GetVisibility() == ESlateVisibility::Collapsed ? ESlateVisibility::SelfHitTestInvisible : ESlateVisibility::Collapsed);
	}
}

void AAmrFleetHUD::DrawHUD()
{
	Super::DrawHUD();
	const UTwinFleetSubsystem* Fleet = GetWorld()->GetSubsystem<UTwinFleetSubsystem>();
	if (!bShowOverlay || !Canvas || !Fleet)
	{
		return;
	}

	TArray<FString> Lines;
	const AAmrFleetGameMode* GameMode = GetWorld()->GetAuthGameMode<AAmrFleetGameMode>();
	if (!Fleet->IsReady())
	{
		Lines.Add(TEXT("Fleet not ready"));
		if (GameMode)
		{
			Lines.Add(GameMode->GetSetupError());
		}
	}
	else
	{
		const FTwinFleetSim& Sim = Fleet->GetSim();
		const FTwinLayout& Layout = Sim.GetLayout();
		const FTwinFleetKpi& Kpi = Sim.GetKpi();
		const double Hours = Kpi.MeasuredSeconds / 3600.0;
		int32 Waiting = 0;
		for (const FTwinFleetRobot& Robot : Sim.GetRobots())
		{
			Waiting += Sim.IsWaiting(Robot) ? 1 : 0;
		}
		Lines.Add(FString::Printf(TEXT("layout %s   %d x %s   traffic control %s   safety %s   sim %.0f s   x%.3g   [C] view  [= / -] speed  [P] pause"),
			*Layout.Id, Sim.GetRobots().Num(), *Sim.GetRobotSpec().Id, Sim.GetTraffic().IsEnabled() ? TEXT("ON") : TEXT("OFF"),
			LexToString(Sim.GetConfig().SafetyMode), Sim.GetSimTime(), Fleet->TimeScale));
		Lines.Add(FString::Printf(TEXT("orders done %d (%.0f /h)   queued %d   waiting robots %d   traffic wait %.0f s   deadlocks %d (unresolved %d)   collisions %d"),
			Kpi.OrdersDone, Hours > 0.0 ? Kpi.OrdersDone / Hours : 0.0, Sim.NumQueued(), Waiting, Kpi.TrafficWaitSeconds,
			Kpi.Deadlocks, Kpi.DeadlocksUnresolved, Kpi.Collisions));
		Lines.Add(FString::Printf(TEXT("protective stops %d (by workers %d)   interventions %d   min robot distance %.2f m   workers %d   min worker gap %.2f m   worker contacts %d"),
			Kpi.ProtectiveStops, Kpi.ProtectiveStopsByWorkers, Kpi.Interventions, Kpi.MinCenterDistance < 1e30 ? Kpi.MinCenterDistance : 0.0,
			Sim.GetWorkers().Num(), Kpi.MinWorkerGap < 1e30 ? Kpi.MinWorkerGap : 0.0, Kpi.WorkerContacts));
		for (const FTwinFleetRobot& Robot : Sim.GetRobots())
		{
			auto NodeName = [&Layout](int32 Node) { return Layout.Nodes.IsValidIndex(Node) ? Layout.Nodes[Node].Id : FString(TEXT("-")); };
			FString Task = TEXT("-");
			if (Robot.Order != INDEX_NONE)
			{
				const FTwinOrder& Order = Sim.GetOrders()[Robot.Order];
				const FTwinTask& Current = Order.Tasks[Robot.TaskIndex];
				Task = FString::Printf(TEXT("%s %s %s"), *Order.Id, LexToString(Current.Kind), *NodeName(Current.Node));
			}
			const TCHAR* Activity = Sim.IsWaiting(Robot) ? TEXT("WAIT")
				: Robot.Follower.IsActive() && Robot.Safety.State == ETwinSafetyState::Protective ? TEXT("STOP")
				: Robot.Follower.IsActive() && Robot.Safety.State == ETwinSafetyState::Warning ? TEXT("SLOW")
				: LexToString(Robot.Activity);
			Lines.Add(FString::Printf(TEXT("%s  %-6s  at %-6s -> %-6s  %-22s  v %.2f m/s  wait %5.0f s  done %d"),
				*Robot.Name, Activity, *NodeName(Robot.Node), *NodeName(Robot.DetourNode != INDEX_NONE ? Robot.DetourNode : Robot.GoalNode),
				*Task, Robot.State.Speed, Robot.WaitSeconds, Robot.OrdersDone));
		}
	}

	UFont* Font = GEngine->GetSmallFont();
	const float LineHeight = 16.0f;
	float Width = 0.0f;
	for (const FString& Line : Lines)
	{
		float LineWidth = 0.0f, Ignored = 0.0f;
		GetTextSize(Line, LineWidth, Ignored, Font);
		Width = FMath::Max(Width, LineWidth);
	}
	const float X = 14.0f;
	float Y = 12.0f;
	DrawRect(FLinearColor(0.0f, 0.0f, 0.0f, 0.55f), X - 8.0f, Y - 5.0f, Width + 16.0f, Lines.Num() * LineHeight + 10.0f);
	for (const FString& Line : Lines)
	{
		DrawText(Line, FLinearColor::White, X, Y, Font);
		Y += LineHeight;
	}
}
