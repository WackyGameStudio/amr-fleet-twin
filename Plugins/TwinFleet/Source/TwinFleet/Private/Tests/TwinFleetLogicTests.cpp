#include "Misc/AutomationTest.h"
#include "TwinDiffDriveModel.h"
#include "TwinFleetGraph.h"
#include "TwinFrames.h"
#include "TwinJson.h"
#include "TwinLayout.h"
#include "TwinPathFollower.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	bool LoadProjectLayout(FAutomationTestBase& Test, const TCHAR* RelativePath, FTwinLayout& Out)
	{
		FString Errors;
		const bool bOk = FTwinLayout::LoadFile(TwinPaths::ResolveProjectPath(RelativePath), Out, Errors);
		Test.TestTrue(FString::Printf(TEXT("%s loads (%s)"), RelativePath, *Errors), bOk);
		return bOk;
	}

	/** Small synthetic layout: square loop A-B-C-D with a diagonal shortcut A-C through a sector. */
	const TCHAR SquareLayout[] = TEXT(R"({
		"format": "amrtwin-layout", "format_version": 1, "id": "square",
		"bounds": {"center": [0, 0], "size": [20, 20]},
		"racks": [],
		"nodes": [
			{"id": "A", "x": -5, "y": -5}, {"id": "B", "x": 5, "y": -5},
			{"id": "C", "x": 5, "y": 5, "kind": "pickup"}, {"id": "D", "x": -5, "y": 5}
		],
		"edges": [
			{"a": "A", "b": "B"}, {"a": "B", "b": "C"}, {"a": "C", "b": "D", "oneway": true},
			{"a": "D", "b": "A"}, {"a": "A", "b": "C", "speed_limit": 0.5}
		],
		"sectors": [__SECTORS__]
	})");

	FTwinLayout Square(FAutomationTestBase& Test, const FString& Sectors)
	{
		FTwinLayout Layout;
		FString Errors;
		Test.TestTrue(TEXT("synthetic layout parses: ") + Errors, FTwinLayout::Parse(FString(SquareLayout).Replace(TEXT("__SECTORS__"), *Sectors), TEXT("square"), Layout, Errors));
		return Layout;
	}

	/** Drive the follower with the model until done or timeout. Returns the end state; tracks max lateral error. */
	FTwinDiffDriveState Drive(FTwinPathFollower& Follower, FTwinDiffDriveState State, const FTwinDiffDriveParams& Dyn, const FTwinFollowerParams& Params,
		double TimeoutSeconds, double& OutSeconds, double& OutMaxSpeed)
	{
		const double Dt = 1.0 / Dyn.StepHz;
		OutSeconds = 0.0;
		OutMaxSpeed = 0.0;
		while (!Follower.IsDone() && OutSeconds < TimeoutSeconds)
		{
			State = TwinDiffDrive::Step(State, Follower.Update(State, Dyn, Params), Dyn, Dt);
			OutSeconds += Dt;
			OutMaxSpeed = FMath::Max(OutMaxSpeed, State.Speed);
		}
		return State;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinLayoutLoadTest, "AmrFleetTwin.TwinFleet.Layout.LoadsGeneratedLayouts",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinLayoutLoadTest::RunTest(const FString& Parameters)
{
	FTwinLayout Layout;
	if (!LoadProjectLayout(*this, TEXT("layouts/w1_base.json"), Layout))
	{
		return false;
	}
	// Counts from the Python generator (python/tests/test_layout.py checks the same file).
	TestEqual(TEXT("nodes"), Layout.Nodes.Num(), 57);
	TestEqual(TEXT("edges"), Layout.Edges.Num(), 61);
	TestEqual(TEXT("parking spots"), Layout.NodesOfKind(TEXT("park")).Num(), 2);
	TestEqual(TEXT("pickups"), Layout.NodesOfKind(TEXT("pickup")).Num(), 24);
	TestEqual(TEXT("stations"), Layout.Stations.Num(), 4);
	TestEqual(TEXT("docks"), Layout.Docks.Num(), 3);
	TestEqual(TEXT("worker routes"), Layout.Workers.Num(), 6);
	TestTrue(TEXT("pickers pause at every bay"), Layout.Workers[1].bPauseAtPoints && !Layout.Workers[0].bPauseAtPoints);
	TestTrue(TEXT("node lookup"), Layout.FindNode(TEXT("S2")) != INDEX_NONE && Layout.FindNode(TEXT("nope")) == INDEX_NONE);

	FTwinLayout Broken;
	FString Errors;
	TestFalse(TEXT("unknown node rejected"), FTwinLayout::Parse(TEXT(R"({"format": "amrtwin-layout", "format_version": 1, "id": "x",
		"bounds": {"center": [0, 0], "size": [1, 1]}, "racks": [], "nodes": [{"id": "A", "x": 0, "y": 0}],
		"edges": [{"a": "A", "b": "Z"}]})"), TEXT("broken"), Broken, Errors));
	TestTrue(TEXT("error names the node"), Errors.Contains(TEXT("unknown node 'Z'")));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinGraphPathTest, "AmrFleetTwin.TwinFleet.Graph.PathsOneWayAndSectors",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinGraphPathTest::RunTest(const FString& Parameters)
{
	// Square: C->D is one-way, A-C diagonal is slow (0.5 m/s).
	{
		const FTwinLayout Layout = Square(*this, TEXT(""));
		FTwinFleetGraph Graph;
		FTwinGraphSettings Settings;
		Settings.NominalSpeed = 1.0;
		Settings.TurnSecondsPerRad = 0.0;
		Graph.Build(Layout, Settings);
		const int32 A = Layout.FindNode(TEXT("A")), B = Layout.FindNode(TEXT("B")), C = Layout.FindNode(TEXT("C")), D = Layout.FindNode(TEXT("D"));
		TArray<int32> Path;
		double Seconds = 0.0;
		TestTrue(TEXT("A->C found"), Graph.FindPath(A, C, Path, &Seconds));
		// Diagonal 14.14 m at 0.5 m/s = 28.3 s; around via B 20 m at 1 m/s = 20 s.
		TestTrue(TEXT("A->C goes around (faster than the slow diagonal)"), Path == TArray<int32>{A, B, C});
		TestNearlyEqual(TEXT("A->C time"), Seconds, 20.0, 1e-9);
		TestTrue(TEXT("D->C found"), Graph.FindPath(D, C, Path));
		TestFalse(TEXT("D->C never uses the one-way C->D backwards"), Path.Num() == 2);
		TestNearlyEqual(TEXT("PathSeconds agrees"), Graph.PathSeconds({A, B, C}), 20.0, 1e-9);
		TestTrue(TEXT("no arc C->D->... reversed"), Graph.FindArc(D, C) == nullptr && Graph.FindArc(C, D) != nullptr);

		// Blocking B forces the diagonal.
		TSet<int32> Blocked = {B};
		TestTrue(TEXT("A->C with B blocked"), Graph.FindPath(A, C, Path, &Seconds, &Blocked));
		TestTrue(TEXT("uses the diagonal"), Path == TArray<int32>{A, C});
	}

	// Forbidden sector over B removes A-B and B-C; speed sector over the diagonal.
	{
		const FTwinLayout Layout = Square(*this, TEXT(R"({"id": "f", "kind": "forbidden", "polygon": [[4, -6], [6, -6], [6, -4], [4, -4]]})"));
		FTwinFleetGraph Graph;
		Graph.Build(Layout);
		TestEqual(TEXT("two edges dropped"), Graph.NumDroppedEdges(), 2);
		TArray<int32> Path;
		TestFalse(TEXT("B unreachable"), Graph.FindPath(Layout.FindNode(TEXT("A")), Layout.FindNode(TEXT("B")), Path));
	}

	// Generated layouts: everything reachable; w1_loop aisles are one-way; station spurs are speed-limited.
	for (const TCHAR* File : {TEXT("layouts/w1_base.json"), TEXT("layouts/w1_loop.json")})
	{
		FTwinLayout Layout;
		if (!LoadProjectLayout(*this, File, Layout))
		{
			continue;
		}
		FTwinFleetGraph Graph;
		Graph.Build(Layout);
		int32 Failures = 0;
		const TArray<int32> Pickups = Layout.NodesOfKind(TEXT("pickup"));
		for (const FTwinLayoutStation& Station : Layout.Stations)
		{
			for (const int32 Pickup : Pickups)
			{
				TArray<int32> Path;
				Failures += Graph.FindPath(Pickup, Station.Node, Path) ? 0 : 1;
				Failures += Graph.FindPath(Station.Node, Pickup, Path) ? 0 : 1;
			}
		}
		TestEqual(FString::Printf(TEXT("%s: every pickup <-> station path exists"), File), Failures, 0);
		const int32 S0 = Layout.FindNode(TEXT("S0"));
		const FTwinGraphArc* Into = nullptr;
		for (const FTwinGraphArc& Arc : Graph.GetArcs())
		{
			if (Arc.To == S0)
			{
				Into = &Arc;
			}
		}
		TestTrue(TEXT("station spur limited to 0.6 m/s"), Into && FMath::IsNearlyEqual(Into->SpeedLimit, 0.6));
	}
	{
		FTwinLayout Loop;
		if (LoadProjectLayout(*this, TEXT("layouts/w1_loop.json"), Loop))
		{
			FTwinFleetGraph Graph;
			Graph.Build(Loop);
			TestTrue(TEXT("aisle 0 eastbound only"), Graph.FindArc(Loop.FindNode(TEXT("A0_0")), Loop.FindNode(TEXT("A0_1"))) != nullptr
				&& Graph.FindArc(Loop.FindNode(TEXT("A0_1")), Loop.FindNode(TEXT("A0_0"))) == nullptr);
			TestTrue(TEXT("aisle 1 westbound only"), Graph.FindArc(Loop.FindNode(TEXT("A1_1")), Loop.FindNode(TEXT("A1_0"))) != nullptr
				&& Graph.FindArc(Loop.FindNode(TEXT("A1_0")), Loop.FindNode(TEXT("A1_1"))) == nullptr);
		}
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinPathFollowerTest, "AmrFleetTwin.TwinFleet.Follower.CornersStopsAndHeading",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinPathFollowerTest::RunTest(const FString& Parameters)
{
	FTwinDiffDriveParams Dyn;   // 1.2 m/s, 0.6 / 1.0 m/s^2, 90 deg/s
	FTwinFollowerParams Params; // rotate in place above 35 deg

	// L-shaped path: 6 m east, 90 deg left, 4 m north, final heading west.
	{
		FTwinPathFollower Follower;
		Follower.SetPath({FVector2D(0, 0), FVector2D(6, 0), FVector2D(6, 4)}, {0.0, 0.0}, TOptional<double>(UE_DOUBLE_PI));
		double Seconds = 0.0, MaxSpeed = 0.0;
		const FTwinDiffDriveState End = Drive(Follower, FTwinDiffDriveState(), Dyn, Params, 60.0, Seconds, MaxSpeed);
		TestTrue(TEXT("L path done"), Follower.IsDone());
		TestTrue(TEXT("ends on the goal"), FVector2D::Distance(FVector2D(End.X, End.Y), FVector2D(6, 4)) <= Params.GoalTolerance + 0.02);
		TestTrue(TEXT("final heading west"), FMath::Abs(TwinFrames::WrapAngle(End.Yaw - UE_DOUBLE_PI)) < FMath::DegreesToRadians(Params.HeadingToleranceDeg + 1.0));
		TestTrue(TEXT("respects the speed limit"), MaxSpeed <= Dyn.MaxSpeed + 1e-9);
		// Lower bound: 10 m at <= 1.2 m/s plus two 90 deg rotations at <= 90 deg/s.
		TestTrue(FString::Printf(TEXT("plausible duration (%.1f s)"), Seconds), Seconds > 10.0 / 1.2 + 2.0 && Seconds < 30.0);
	}

	// The robot must stop at the sharp corner: measure the closest approach to the corner and the speed there.
	{
		FTwinPathFollower Follower;
		Follower.SetPath({FVector2D(0, 0), FVector2D(6, 0), FVector2D(6, 4)}, {0.0, 0.0}, TOptional<double>());
		FTwinDiffDriveState State;
		const double Dt = 1.0 / Dyn.StepHz;
		double MaxLateral = 0.0;
		double SpeedNearCorner = 10.0;
		for (int32 Step = 0; Step < 3000 && !Follower.IsDone(); ++Step)
		{
			State = TwinDiffDrive::Step(State, Follower.Update(State, Dyn, Params), Dyn, Dt);
			if (State.X < 5.9)
			{
				MaxLateral = FMath::Max(MaxLateral, FMath::Abs(State.Y));
			}
			// The follower stops anywhere within GoalTolerance of a stop point.
			if (FVector2D::Distance(FVector2D(State.X, State.Y), FVector2D(6, 0)) < Params.GoalTolerance + 0.01)
			{
				SpeedNearCorner = FMath::Min(SpeedNearCorner, FMath::Abs(State.Speed));
			}
		}
		TestTrue(TEXT("stays on the first leg"), MaxLateral < 0.01);
		TestTrue(TEXT("comes (almost) to rest at the sharp corner"), SpeedNearCorner < 0.06);
	}

	// Gentle bend (20 deg) is driven through without stopping.
	{
		FTwinPathFollower Follower;
		const FVector2D Bend(5, 0);
		const FVector2D End = Bend + 5.0 * FVector2D(FMath::Cos(FMath::DegreesToRadians(20.0)), FMath::Sin(FMath::DegreesToRadians(20.0)));
		Follower.SetPath({FVector2D(0, 0), Bend, End}, {0.0, 0.0}, TOptional<double>());
		FTwinDiffDriveState State;
		const double Dt = 1.0 / Dyn.StepHz;
		double MinSpeedMidway = 10.0;
		for (int32 Step = 0; Step < 3000 && !Follower.IsDone(); ++Step)
		{
			State = TwinDiffDrive::Step(State, Follower.Update(State, Dyn, Params), Dyn, Dt);
			if (State.X > 4.0 && State.X < 6.0)
			{
				MinSpeedMidway = FMath::Min(MinSpeedMidway, State.Speed);
			}
		}
		TestTrue(TEXT("gentle bend done"), Follower.IsDone());
		TestTrue(FString::Printf(TEXT("keeps moving through the bend (min %.2f m/s)"), MinSpeedMidway), MinSpeedMidway > Params.CornerSpeed * 0.8);
	}

	// Segment speed limit is respected (second segment at 0.3 m/s).
	{
		FTwinPathFollower Follower;
		Follower.SetPath({FVector2D(0, 0), FVector2D(4, 0), FVector2D(10, 0)}, {0.0, 0.3}, TOptional<double>());
		FTwinDiffDriveState State;
		const double Dt = 1.0 / Dyn.StepHz;
		double MaxSlowSpeed = 0.0;
		for (int32 Step = 0; Step < 5000 && !Follower.IsDone(); ++Step)
		{
			State = TwinDiffDrive::Step(State, Follower.Update(State, Dyn, Params), Dyn, Dt);
			if (State.X > 4.05)
			{
				MaxSlowSpeed = FMath::Max(MaxSlowSpeed, State.Speed);
			}
		}
		TestTrue(FString::Printf(TEXT("slow segment respected (max %.3f m/s)"), MaxSlowSpeed), MaxSlowSpeed <= 0.3 + 0.02);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinPathFollowerHoldTest, "AmrFleetTwin.TwinFleet.Follower.HoldPoint",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinPathFollowerHoldTest::RunTest(const FString& Parameters)
{
	FTwinDiffDriveParams Dyn;
	FTwinFollowerParams Params;
	const double Dt = 1.0 / Dyn.StepHz;
	FTwinPathFollower Follower;
	Follower.SetPath({FVector2D(0, 0), FVector2D(3, 0), FVector2D(6, 0), FVector2D(9, 0)}, {0.0, 0.0, 0.0}, TOptional<double>());
	Follower.SetHold(1);
	FTwinDiffDriveState State;
	for (int32 Step = 0; Step < 1500; ++Step)
	{
		State = TwinDiffDrive::Step(State, Follower.Update(State, Dyn, Params), Dyn, Dt);
	}
	TestTrue(FString::Printf(TEXT("stops on the hold point (x %.3f)"), State.X), FMath::Abs(State.X - 3.0) <= Params.GoalTolerance + 0.01);
	TestTrue(TEXT("reports held"), Follower.IsHeld());
	TestTrue(TEXT("at rest"), FMath::Abs(State.Speed) < 1e-6);

	// Moving the hold to the end lets it finish; a hold on a straight waypoint does not make it turn.
	Follower.SetHold(3);
	double MaxLateral = 0.0;
	for (int32 Step = 0; Step < 1500 && !Follower.IsDone(); ++Step)
	{
		State = TwinDiffDrive::Step(State, Follower.Update(State, Dyn, Params), Dyn, Dt);
		MaxLateral = FMath::Max(MaxLateral, FMath::Abs(State.Y));
	}
	TestTrue(TEXT("finishes after release"), Follower.IsDone() && !Follower.IsHeld());
	TestTrue(TEXT("stays on the line"), MaxLateral < 0.01);

	// Hold advanced while approaching: no stop at the old hold point.
	FTwinPathFollower Moving;
	Moving.SetPath({FVector2D(0, 0), FVector2D(3, 0), FVector2D(6, 0), FVector2D(9, 0)}, {0.0, 0.0, 0.0}, TOptional<double>());
	Moving.SetHold(1);
	FTwinDiffDriveState Run;
	double MinSpeedAround3 = 10.0;
	for (int32 Step = 0; Step < 1500 && !Moving.IsDone(); ++Step)
	{
		if (Run.X > 1.0)
		{
			Moving.SetHold(3);
		}
		Run = TwinDiffDrive::Step(Run, Moving.Update(Run, Dyn, Params), Dyn, Dt);
		if (Run.X > 2.5 && Run.X < 3.5)
		{
			MinSpeedAround3 = FMath::Min(MinSpeedAround3, Run.Speed);
		}
	}
	TestTrue(FString::Printf(TEXT("hold moved before braking: drives through the old hold point (min %.2f m/s)"), MinSpeedAround3), MinSpeedAround3 > 1.0);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
