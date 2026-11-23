#include "Misc/AutomationTest.h"
#include "TwinFleetScenario.h"
#include "TwinFleetSim.h"
#include "TwinFleetWorkers.h"
#include "TwinLayout.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	FTwinLayoutWorkerRoute MakeRoute(TArray<FVector2D> Points, double Speed, double Pause, bool bAtPoints)
	{
		FTwinLayoutWorkerRoute Route;
		Route.Id = TEXT("r");
		Route.Points = MoveTemp(Points);
		Route.Speed = Speed;
		Route.PauseSeconds = Pause;
		Route.bPauseAtPoints = bAtPoints;
		return Route;
	}

	/** Line L - M - R (12 m) and a worker route ending on M, so the worker stands in the robot's way. */
	const TCHAR CrossingLayout[] = TEXT(R"({
		"format": "amrtwin-layout", "format_version": 1, "id": "crossing",
		"bounds": {"center": [0, 0], "size": [20, 12]},
		"racks": [],
		"nodes": [{"id": "L", "x": -6, "y": 0}, {"id": "M", "x": 0, "y": 0}, {"id": "R", "x": 6, "y": 0}],
		"edges": [{"a": "L", "b": "M"}, {"a": "M", "b": "R"}],
		"workers": [{"id": "crosser", "points": [[0, -2], [0, 0]], "speed": 1.0, "pause_s": 20}]
	})");

	FTwinFleetSim RunCrossing(FAutomationTestBase& Test, ETwinSafetyMode Safety, double Seconds)
	{
		FTwinLayout Layout;
		FString Errors;
		Test.TestTrue(TEXT("crossing layout parses: ") + Errors, FTwinLayout::Parse(CrossingLayout, TEXT("crossing"), Layout, Errors));
		FTwinFleetConfig Config;
		Config.SafetyMode = Safety;
		Config.Workers.Count = 1;
		FTwinFleetSim Sim;
		Sim.Setup(Layout, FTwinRobotSpec(), Config);
		Sim.AddRobot(Layout.FindNode(TEXT("L")));
		Sim.SubmitOrder(TEXT("east"), {FTwinTask{ETwinTaskKind::Move, Layout.FindNode(TEXT("R")), 0.0}});
		Sim.StepN(FMath::RoundToInt(Seconds / Sim.GetStepSeconds()));
		return Sim;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinWorkerCrowdTest, "AmrFleetTwin.TwinFleet.Workers.RoutesPausesAndBlocking",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinWorkerCrowdTest::RunTest(const FString& Parameters)
{
	const auto Free = [](const FVector2D&, const FVector2D&) { return false; };
	FTwinWorkerParams Params;
	Params.PauseJitter = 0.0;

	// Back and forth on a 4 m line at 1 m/s with 2 s pauses at the ends: stays on the line, reaches both ends.
	{
		Params.Count = 1;
		FTwinWorkerCrowd Crowd;
		Crowd.Setup({MakeRoute({FVector2D(0, 0), FVector2D(4, 0)}, 1.0, 2.0, false)}, Params, 1);
		double MinX = 10.0, MaxX = -10.0, MaxY = 0.0;
		int32 Paused = 0;
		for (int32 Step = 0; Step < 50 * 30; ++Step)
		{
			Crowd.Step(0.02, Free);
			const FTwinWorker& W = Crowd.GetWorkers()[0];
			MinX = FMath::Min(MinX, W.Position.X);
			MaxX = FMath::Max(MaxX, W.Position.X);
			MaxY = FMath::Max(MaxY, FMath::Abs(W.Position.Y));
			Paused += W.bWalking ? 0 : 1;
		}
		TestTrue(TEXT("reaches both ends"), MinX < 1e-6 && MaxX > 4.0 - 1e-6);
		TestTrue(TEXT("stays on the route"), MaxY < 1e-9 && MinX >= 0.0 && MaxX <= 4.0);
		// 30 s = 4 m walks (4 s each) + 2 s pauses: about a third of the time standing.
		TestTrue(FString::Printf(TEXT("pauses at the ends (%d of 1500 steps)"), Paused), Paused > 300 && Paused < 700);
	}

	// Pause at every point: a picker walking 3 bays stops at the middle one too.
	{
		Params.Count = 1;
		FTwinWorkerCrowd Crowd;
		Crowd.Setup({MakeRoute({FVector2D(0, 0), FVector2D(3, 0), FVector2D(6, 0)}, 1.0, 5.0, true)}, Params, 1);
		bool bPausedAtMiddle = false;
		for (int32 Step = 0; Step < 50 * 40; ++Step)
		{
			Crowd.Step(0.02, Free);
			const FTwinWorker& W = Crowd.GetWorkers()[0];
			bPausedAtMiddle |= W.PauseLeft > 1.0 && FMath::Abs(W.Position.X - 3.0) < 1e-6;
		}
		TestTrue(TEXT("pauses at the middle bay"), bPausedAtMiddle);
	}

	// Blocked in front: waits, then turns around after TurnAroundSeconds.
	{
		Params.Count = 1;
		FTwinWorkerCrowd Crowd;
		Crowd.Setup({MakeRoute({FVector2D(0, 0), FVector2D(10, 0)}, 1.0, 0.0, false)}, Params, 1);
		const int32 StartDirection = Crowd.GetWorkers()[0].Direction;
		const FVector2D Start = Crowd.GetWorkers()[0].Position;
		const auto Wall = [](const FVector2D&, const FVector2D&) { return true; };
		Crowd.Step(1.0, Wall);
		TestTrue(TEXT("does not move while blocked"), Crowd.GetWorkers()[0].Position.Equals(Start));
		Crowd.Step(2.5, Wall);
		TestEqual(TEXT("turned around"), Crowd.GetWorkers()[0].Direction, -StartDirection);
	}

	// Several workers share routes round-robin and the layout is deterministic per seed.
	{
		Params.Count = 5;
		FTwinWorkerCrowd A, B;
		const TArray<FTwinLayoutWorkerRoute> Routes = {MakeRoute({FVector2D(0, 0), FVector2D(10, 0)}, 1.0, 1.0, false),
			MakeRoute({FVector2D(0, 5), FVector2D(10, 5)}, 1.0, 1.0, false)};
		A.Setup(Routes, Params, 3);
		B.Setup(Routes, Params, 3);
		TestEqual(TEXT("five workers"), A.Num(), 5);
		TestEqual(TEXT("worker 2 on route 0"), A.GetWorkers()[2].Route, 0);
		TestEqual(TEXT("worker 3 on route 1"), A.GetWorkers()[3].Route, 1);
		for (int32 Step = 0; Step < 500; ++Step)
		{
			A.Step(0.02, Free);
			B.Step(0.02, Free);
		}
		bool bSame = true;
		for (int32 Index = 0; Index < 5; ++Index)
		{
			bSame &= A.GetWorkers()[Index].Position.Equals(B.GetWorkers()[Index].Position, 0.0);
		}
		TestTrue(TEXT("deterministic"), bSame);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinWorkerSafetyTest, "AmrFleetTwin.TwinFleet.Workers.ScannerStopsForWorker",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinWorkerSafetyTest::RunTest(const FString& Parameters)
{
	// A worker stands on M for 10-30 s: with the scanner the robot stops short of them, then finishes.
	{
		const FTwinFleetSim Sim = RunCrossing(*this, ETwinSafetyMode::SpeedLinked, 90.0);
		const FTwinFleetKpi& Kpi = Sim.GetKpi();
		AddInfo(FString::Printf(TEXT("scanner: stops by workers %d, min gap %.2f m, contacts %d"), Kpi.ProtectiveStopsByWorkers, Kpi.MinWorkerGap, Kpi.WorkerContacts));
		TestTrue(TEXT("protective stop caused by the worker"), Kpi.ProtectiveStopsByWorkers >= 1);
		TestEqual(TEXT("no contact"), Kpi.WorkerContacts, 0);
		TestTrue(TEXT("kept a gap"), Kpi.MinWorkerGap > 0.05);
		TestEqual(TEXT("no intervention for a worker"), Kpi.Interventions, 0);
		TestEqual(TEXT("order done once the worker left"), Kpi.OrdersDone, 1);
	}
	// Without the scanner the robot drives through the worker.
	{
		const FTwinFleetSim Sim = RunCrossing(*this, ETwinSafetyMode::Off, 90.0);
		TestTrue(TEXT("contact without scanner"), Sim.GetKpi().WorkerContacts >= 1);
		TestTrue(TEXT("KPI lists workers"), Sim.KpiJson().Contains(TEXT("\"workers\"")));
	}
	// Scenario block.
	{
		FTwinScenario Scenario;
		FString Errors;
		TestTrue(TEXT("workers block parses"), FTwinScenario::Parse(TEXT(R"({"format": "amrtwin-scenario", "format_version": 1, "id": "w",
			"robots": 2, "workers": {"count": 4, "radius": 0.3, "turn_around_s": 2}})"), TEXT("w"), Scenario, Errors));
		TestTrue(TEXT("worker values"), Scenario.Config.Workers.Count == 4 && FMath::IsNearlyEqual(Scenario.Config.Workers.Radius, 0.3));
		TestTrue(TEXT("override"), Scenario.ApplyCommandLine(TEXT("-AmrWorkers=6"), TEXT("Amr"), Errors) && Scenario.Config.Workers.Count == 6);
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
