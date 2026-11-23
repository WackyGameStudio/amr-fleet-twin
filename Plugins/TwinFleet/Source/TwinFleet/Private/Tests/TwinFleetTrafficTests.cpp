#include "Algo/Count.h"
#include "Misc/AutomationTest.h"
#include "TwinFleetGraph.h"
#include "TwinFleetSim.h"
#include "TwinJson.h"
#include "TwinLayout.h"
#include "TwinTrafficController.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	/**
	 * Two-way aisle K: L - A - B - C - R (A, B, C inside), bypass L - U - V - R.
	 * Crossing X: M -> P = Q -> N (P - Q is a one-edge two-way corridor, the rest one-way).
	 */
	const TCHAR TrafficLayout[] = TEXT(R"({
		"format": "amrtwin-layout", "format_version": 1, "id": "traffic",
		"bounds": {"center": [0, 0], "size": [30, 24]},
		"racks": [],
		"nodes": [
			{"id": "L", "x": -6, "y": 0}, {"id": "A", "x": -3, "y": 0, "kind": "pickup"}, {"id": "B", "x": 0, "y": 0, "kind": "pickup"},
			{"id": "C", "x": 3, "y": 0, "kind": "pickup"}, {"id": "R", "x": 6, "y": 0},
			{"id": "U", "x": -6, "y": 4}, {"id": "V", "x": 6, "y": 4},
			{"id": "M", "x": -9, "y": -4}, {"id": "P", "x": -6, "y": -4}, {"id": "Q", "x": -3, "y": -4}, {"id": "N", "x": 0, "y": -4}
		],
		"edges": [
			{"a": "L", "b": "A", "lane": "single", "corridor": "K"}, {"a": "A", "b": "B", "lane": "single", "corridor": "K"},
			{"a": "B", "b": "C", "lane": "single", "corridor": "K"}, {"a": "C", "b": "R", "lane": "single", "corridor": "K"},
			{"a": "L", "b": "U"}, {"a": "U", "b": "V"}, {"a": "V", "b": "R"},
			{"a": "M", "b": "P", "oneway": true}, {"a": "P", "b": "Q", "lane": "single", "corridor": "X"}, {"a": "Q", "b": "N", "oneway": true}
		]
	})");

	FTwinFleetSim RunSaturated(FAutomationTestBase& Test, const TCHAR* LayoutId, int32 NumRobots, bool bTraffic, double Seconds, int32 Seed = 1,
		ETwinSafetyMode Safety = ETwinSafetyMode::SpeedLinked)
	{
		FTwinFleetConfig Config;
		Config.Traffic.bEnabled = bTraffic;
		Config.SafetyMode = Safety;
		Config.SaturateQueue = NumRobots;
		Config.Seed = Seed;
		FTwinFleetSim Sim;
		FString Error;
		Test.TestTrue(FString::Printf(TEXT("%s sets up (%s)"), LayoutId, *Error),
			Sim.Setup(FString::Printf(TEXT("layouts/%s.json"), LayoutId), TEXT("robots/amr_small.json"), Config, Error));
		for (const int32 Node : Sim.StartNodes(NumRobots))
		{
			Test.TestTrue(TEXT("robot placed"), Sim.AddRobot(Node) != INDEX_NONE);
		}
		Sim.StepN(FMath::RoundToInt(Seconds / Sim.GetStepSeconds()));
		const FTwinFleetKpi& Kpi = Sim.GetKpi();
		Test.AddInfo(FString::Printf(TEXT("%s x%d traffic %s, %.0f s: %d orders, wait %.0f s, deadlocks %d (replan %d, evacuate %d, unresolved %d), stalls %d, nudges %d, collisions %d"),
			LayoutId, NumRobots, bTraffic ? TEXT("on") : TEXT("off"), Seconds, Kpi.OrdersDone, Kpi.TrafficWaitSeconds, Kpi.Deadlocks, Kpi.DeadlockReplans,
			Kpi.DeadlockEvacuations, Kpi.DeadlocksUnresolved, Kpi.Stalls, Kpi.Nudges, Kpi.Collisions));
		return Sim;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinTrafficReservationTest, "AmrFleetTwin.TwinFleet.Traffic.ReservationsCorridorsAndCycles",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinTrafficReservationTest::RunTest(const FString& Parameters)
{
	FTwinLayout Layout;
	FString Errors;
	if (!TestTrue(TEXT("synthetic layout parses: ") + Errors, FTwinLayout::Parse(TrafficLayout, TEXT("traffic"), Layout, Errors)))
	{
		return false;
	}
	FTwinFleetGraph Graph;
	Graph.Build(Layout);
	FTwinTrafficSettings Settings;
	Settings.ReleaseDistance = 1.1;
	Settings.ConflictDistance = 1.1;
	FTwinTrafficController Traffic;
	Traffic.Build(Layout, Graph, Settings);
	Traffic.SetNumRobots(3);
	auto N = [&Layout](const TCHAR* Id) { return Layout.FindNode(Id); };
	const int32 K = Traffic.CorridorOfArc(N(TEXT("A")), N(TEXT("B")));
	const int32 X = Traffic.CorridorOfArc(N(TEXT("P")), N(TEXT("Q")));

	TestEqual(TEXT("two two-way corridors"), Traffic.NumCorridors(), 2);
	TestTrue(TEXT("aisle interiors"), Traffic.CorridorInteriors(K) == TArray<int32>({N(TEXT("A")), N(TEXT("B")), N(TEXT("C"))}));
	TestTrue(TEXT("crossing has no interior"), Traffic.CorridorInteriors(X).Num() == 0);
	TestTrue(TEXT("L->A is a mouth, A->B is not"), Traffic.IsMouth(N(TEXT("L")), N(TEXT("A"))) && !Traffic.IsMouth(N(TEXT("A")), N(TEXT("B"))));
	TestTrue(TEXT("plain edges have no corridor"), Traffic.CorridorOfArc(N(TEXT("U")), N(TEXT("V"))) == INDEX_NONE);

	TestTrue(TEXT("robot 0 placed on L"), Traffic.Place(0, N(TEXT("L"))));
	TestTrue(TEXT("robot 1 placed on R"), Traffic.Place(1, N(TEXT("R"))));
	TestFalse(TEXT("L is taken"), Traffic.Place(2, N(TEXT("L"))));

	// Robot 0 enters the aisle eastbound: two nodes ahead, aisle locked.
	const TArray<int32> East = {N(TEXT("L")), N(TEXT("A")), N(TEXT("B")), N(TEXT("C")), N(TEXT("R"))};
	int32 Hold0 = Traffic.Advance(0, East, 0, 0);
	TestEqual(TEXT("robot 0 holds two nodes ahead"), Hold0, 2);
	TestEqual(TEXT("aisle locked by robot 0"), Traffic.CorridorOwner(K), 0);
	TestEqual(TEXT("A held by robot 0"), Traffic.NodeOwner(N(TEXT("A"))), 0);

	// Robot 1 wants the aisle westbound: blocked by robot 0's lock, keeps nothing new.
	const TArray<int32> West = {N(TEXT("R")), N(TEXT("C")), N(TEXT("B")), N(TEXT("A")), N(TEXT("L"))};
	TestEqual(TEXT("robot 1 cannot enter"), Traffic.Advance(1, West, 0, 0), 0);
	TestTrue(TEXT("robot 1 blocked by robot 0"), Traffic.GetRobot(1).BlockedBy == TArray<int32>({0}));
	TestEqual(TEXT("C still free"), Traffic.NodeOwner(N(TEXT("C"))), (int32)INDEX_NONE);

	// Robot 0 at B: passed nodes behind are released, C is taken, R (robot 1) is not.
	Traffic.ReleaseBehind(0, Graph.GetPositions()[N(TEXT("B"))], East, 2, Hold0);
	TestEqual(TEXT("L released"), Traffic.NodeOwner(N(TEXT("L"))), (int32)INDEX_NONE);
	TestEqual(TEXT("A released"), Traffic.NodeOwner(N(TEXT("A"))), (int32)INDEX_NONE);
	TestEqual(TEXT("aisle still locked"), Traffic.CorridorOwner(K), 0);
	Hold0 = Traffic.Advance(0, East, 2, Hold0);
	TestEqual(TEXT("robot 0 reaches C only"), Hold0, 3);
	TestTrue(TEXT("robot 0 blocked by robot 1"), Traffic.GetRobot(0).BlockedBy == TArray<int32>({1}));

	// Both wait: a 2-robot cycle, reported only after the confirmation time.
	TArray<int32> Cycle;
	Traffic.NoteWaiting(0, true, 0.5);
	Traffic.NoteWaiting(1, true, 0.5);
	TestFalse(TEXT("no cycle before confirmation"), Traffic.FindCycle(Cycle));
	Traffic.NoteWaiting(0, true, 1.0);
	Traffic.NoteWaiting(1, true, 1.0);
	TestTrue(TEXT("cycle found"), Traffic.FindCycle(Cycle));
	Cycle.Sort();
	TestTrue(TEXT("cycle = robots 0 and 1"), Cycle == TArray<int32>({0, 1}));
	const TSet<int32> Held = Traffic.NodesHeldBy({0});
	TestTrue(TEXT("held set covers the locked aisle"), Held.Contains(N(TEXT("A"))) && Held.Contains(N(TEXT("C"))) && !Held.Contains(N(TEXT("R"))));

	// Crossing: taken together with its far end, released once the robot is past it.
	TestTrue(TEXT("robot 2 placed on M"), Traffic.Place(2, N(TEXT("M"))));
	const TArray<int32> Cross = {N(TEXT("M")), N(TEXT("P")), N(TEXT("Q")), N(TEXT("N"))};
	const int32 Hold2 = Traffic.Advance(2, Cross, 0, 0);
	TestEqual(TEXT("mouth P is reserved together with Q"), Hold2, 2);
	TestEqual(TEXT("crossing locked"), Traffic.CorridorOwner(X), 2);
	Traffic.ReleaseBehind(2, Graph.GetPositions()[N(TEXT("Q"))], Cross, 2, Hold2);
	TestEqual(TEXT("crossing unlocked after passing"), Traffic.CorridorOwner(X), (int32)INDEX_NONE);
	TestEqual(TEXT("P released"), Traffic.NodeOwner(N(TEXT("P"))), (int32)INDEX_NONE);
	TestEqual(TEXT("Q kept"), Traffic.NodeOwner(N(TEXT("Q"))), 2);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinFleetTransportTest, "AmrFleetTwin.TwinFleet.Sim.TransportOrderAndReturn",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinFleetTransportTest::RunTest(const FString& Parameters)
{
	FTwinFleetSim Sim;
	FString Error;
	if (!TestTrue(TEXT("setup"), Sim.Setup(TEXT("layouts/w1_base.json"), TEXT("robots/amr_small.json"), FTwinFleetConfig(), Error)))
	{
		return false;
	}
	const FTwinLayout& Layout = Sim.GetLayout();
	const int32 Dock = Layout.FindNode(TEXT("D0"));
	const int32 Robot = Sim.AddRobot(Dock);
	TestEqual(TEXT("robot 0"), Robot, 0);
	TestEqual(TEXT("second robot cannot start on the same node"), Sim.AddRobot(Dock), (int32)INDEX_NONE);
	const int32 Order = Sim.SubmitTransport(Layout.FindNode(TEXT("A1_3")), Layout.FindNode(TEXT("S1")));
	TestEqual(TEXT("macro expands to pickup + drop"), Sim.GetOrders()[Order].Tasks.Num(), 2);

	bool bPicked = false;
	for (int32 Step = 0; Step < 300 * 50 && Sim.GetOrders()[Order].State != ETwinOrderState::Done; ++Step)
	{
		Sim.Step();
		const FTwinFleetRobot& R = Sim.GetRobots()[Robot];
		bPicked |= R.Activity == ETwinRobotActivity::Work && R.Node == Layout.FindNode(TEXT("A1_3"));
	}
	const FTwinOrder& Done = Sim.GetOrders()[Order];
	TestEqual(TEXT("order done"), Done.State, ETwinOrderState::Done);
	TestTrue(TEXT("picked at A1_3"), bPicked);
	TestEqual(TEXT("dropped at S1"), Sim.GetRobots()[Robot].Node, Layout.FindNode(TEXT("S1")));
	TestTrue(FString::Printf(TEXT("cycle covers pick 4 s + transfer 6 s + driving (%.1f s)"), Done.DoneTime - Done.AssignedTime),
		Done.DoneTime - Done.AssignedTime > 4.0 + 6.0 + 20.0);

	// Event log: queued -> assigned -> done, in sequence, at the order's times.
	const TArray<FTwinFleetEvent>& Events = Sim.GetEvents();
	if (TestEqual(TEXT("three order events"), Events.Num(), 3))
	{
		const ETwinFleetEventKind Expected[] = {ETwinFleetEventKind::OrderQueued, ETwinFleetEventKind::OrderAssigned, ETwinFleetEventKind::OrderDone};
		for (int32 Index = 0; Index < 3; ++Index)
		{
			TestEqual(FString::Printf(TEXT("event %d kind"), Index), Events[Index].Kind, Expected[Index]);
			TestEqual(FString::Printf(TEXT("event %d seq"), Index), Events[Index].Seq, static_cast<int64>(Index));
			TestEqual(FString::Printf(TEXT("event %d order"), Index), Events[Index].Order, Order);
		}
		TestEqual(TEXT("assigned to the robot"), Events[1].Robot, Robot);
		TestEqual(TEXT("done at the order's done time"), Events[2].Time, Done.DoneTime);
		TestEqual(TEXT("order events are info"), SeverityOf(Events[2].Kind), ETwinFleetSeverity::Info);
	}
	TestEqual(TEXT("next seq"), Sim.GetNextEventSeq(), static_cast<int64>(3));

	// Idle: drives back to its dock.
	Sim.StepN(120 * 50);
	TestEqual(TEXT("back home"), Sim.GetRobots()[Robot].Node, Dock);
	TestEqual(TEXT("idle"), Sim.GetRobots()[Robot].Activity, ETwinRobotActivity::Idle);
	TestEqual(TEXT("no traffic wait alone"), Sim.GetKpi().TrafficWaitSeconds, 0.0);

	// The log is bounded; Seq keeps counting.
	const int32 Extra = FTwinFleetSim::MaxEvents + 500;
	for (int32 Index = 0; Index < Extra; ++Index)
	{
		Sim.SubmitTransport(Layout.FindNode(TEXT("A1_3")), Layout.FindNode(TEXT("S1")));
	}
	TestTrue(TEXT("log trimmed"), Sim.GetEvents().Num() <= FTwinFleetSim::MaxEvents);
	TestTrue(TEXT("log keeps at least half"), Sim.GetEvents().Num() >= FTwinFleetSim::MaxEvents / 2);
	TestEqual(TEXT("last seq"), Sim.GetEvents().Last().Seq, static_cast<int64>(3 + Extra - 1));
	TestEqual(TEXT("seq contiguous"), Sim.GetEvents().Last().Seq - Sim.GetEvents()[0].Seq, static_cast<int64>(Sim.GetEvents().Num() - 1));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinFleetSaturatedTest, "AmrFleetTwin.TwinFleet.Sim.SaturatedFleetNoCollisionsDeterministic",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinFleetSaturatedTest::RunTest(const FString& Parameters)
{
	for (const TCHAR* LayoutId : {TEXT("w1_base"), TEXT("w1_loop")})
	{
		const FTwinFleetSim Sim = RunSaturated(*this, LayoutId, 8, true, 1200.0);
		const FTwinFleetKpi& Kpi = Sim.GetKpi();
		TestEqual(FString::Printf(TEXT("%s: no footprint overlap with traffic control"), LayoutId), Kpi.Collisions, 0);
		TestTrue(FString::Printf(TEXT("%s: orders flow (%d)"), LayoutId, Kpi.OrdersDone), Kpi.OrdersDone > 40);
		TestEqual(FString::Printf(TEXT("%s: no failed orders"), LayoutId), Kpi.OrdersFailed, 0);
		TestEqual(FString::Printf(TEXT("%s: no unresolved deadlock"), LayoutId), Kpi.DeadlocksUnresolved, 0);
	}

	// Same setup and seed: identical trajectories and KPIs.
	const FTwinFleetSim First = RunSaturated(*this, TEXT("w1_base"), 6, true, 600.0, 7);
	const FTwinFleetSim Second = RunSaturated(*this, TEXT("w1_base"), 6, true, 600.0, 7);
	TestEqual(TEXT("trajectory hash repeats"), First.TrajectoryHash(), Second.TrajectoryHash());
	TestEqual(TEXT("KPI report repeats"), First.KpiJson(), Second.KpiJson());
	TestEqual(TEXT("event count repeats"), First.GetNextEventSeq(), Second.GetNextEventSeq());
	TestTrue(TEXT("events recorded"), First.GetNextEventSeq() > 0);

	// Without traffic control and without scanners robots drive through each other: the overlap counter must see it.
	const FTwinFleetSim Off = RunSaturated(*this, TEXT("w1_base"), 8, false, 600.0, 1, ETwinSafetyMode::Off);
	TestTrue(TEXT("overlaps counted without traffic control"), Off.GetKpi().Collisions > 0);
	const int32 CollisionEvents = Algo::CountIf(Off.GetEvents(), [](const FTwinFleetEvent& E) { return E.Kind == ETwinFleetEventKind::Collision; });
	TestTrue(FString::Printf(TEXT("collision events (%d) cover the measured overlaps (%d)"), CollisionEvents, Off.GetKpi().Collisions),
		CollisionEvents >= Off.GetKpi().Collisions);
	TestEqual(TEXT("collisions are alarms"), SeverityOf(ETwinFleetEventKind::Collision), ETwinFleetSeverity::Alarm);
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
