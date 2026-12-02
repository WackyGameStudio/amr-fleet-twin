#include "Misc/AutomationTest.h"
#include "TwinFleetLink.h"
#include "TwinFleetSim.h"
#include "TwinJson.h"
#include "TwinLayout.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	bool LoadV2Spec(FAutomationTestBase& Test, FTwinRobotSpec& Out)
	{
		FString Errors;
		const bool bOk = FTwinRobotSpec::LoadFile(TwinPaths::ResolveProjectPath(TEXT("robots/amr_small.json")), Out, Errors);
		Test.TestTrue(FString::Printf(TEXT("amr_small.json loads (%s)"), *Errors), bOk);
		return bOk;
	}

	/**
	 * Free-space plaza layout:
	 *   West (-6, 0) -- Mid (0, 0) -- East (6, 0) (wide tolerance = 2.5 m inside free_space)
	 *   Alternative top bypass West (-6, 0) -- U (-6, 4) -- V (6, 4) -- East (6, 0)
	 */
	const TCHAR PlazaLayout[] = TEXT(R"({
		"format": "amrtwin-layout", "format_version": 1, "id": "plaza_v2",
		"bounds": {"center": [0, 0], "size": [24, 18]},
		"racks": [],
		"nodes": [
			{"id": "W", "x": -6, "y": 0, "kind": "park", "heading_deg": 0},
			{"id": "M", "x": 0, "y": 0, "kind": "waypoint"},
			{"id": "E", "x": 6, "y": 0, "kind": "park", "heading_deg": 180},
			{"id": "U", "x": -6, "y": 4, "kind": "waypoint"},
			{"id": "V", "x": 6, "y": 4, "kind": "waypoint"}
		],
		"edges": [
			{"a": "W", "b": "M", "width": 5.0, "corridor_tolerance": 2.5},
			{"a": "M", "b": "E", "width": 5.0, "corridor_tolerance": 2.5},
			{"a": "W", "b": "U", "width": 4.0, "corridor_tolerance": 1.2},
			{"a": "U", "b": "V", "width": 4.0, "corridor_tolerance": 1.2},
			{"a": "V", "b": "E", "width": 4.0, "corridor_tolerance": 1.2}
		],
		"sectors": [
			{"id": "plaza", "kind": "free_space", "polygon": [[-8, -4], [8, -4], [8, 6], [-8, 6]]}
		]
	})");
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinAmrV2HeadOnAvoidanceTest, "AmrFleetTwin.TwinFleet.AmrV2.HeadOnMutualAvoidance",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTwinAmrV2HeadOnAvoidanceTest::RunTest(const FString& Parameters)
{
	FTwinLayout Layout;
	FTwinRobotSpec Spec;
	FString Errors;
	if (!FTwinLayout::Parse(PlazaLayout, TEXT("plaza"), Layout, Errors) || !LoadV2Spec(*this, Spec))
	{
		AddError(Errors);
		return false;
	}
	FTwinFleetConfig Config;
	Config.NavMode = ETwinNavMode::HybridAmr;
	Config.SafetyMode = ETwinSafetyMode::SpeedLinked;
	Config.Traffic.bEnabled = true;

	FTwinFleetSim Sim;
	Sim.Setup(Layout, Spec, Config);
	const int32 R0 = Sim.AddRobot(Layout.FindNode(TEXT("W")));
	const int32 R1 = Sim.AddRobot(Layout.FindNode(TEXT("E")));
	TestTrue(TEXT("robots placed"), R0 == 0 && R1 == 1);

	FTwinTask T0;
	T0.Kind = ETwinTaskKind::Move;
	T0.Node = Layout.FindNode(TEXT("E"));
	FTwinTask T1;
	T1.Kind = ETwinTaskKind::Move;
	T1.Node = Layout.FindNode(TEXT("W"));
	Sim.SubmitOrder(TEXT("headon_0"), {T0}, 1, TEXT(""), R0);
	Sim.SubmitOrder(TEXT("headon_1"), {T1}, 1, TEXT(""), R1);

	Sim.StepN(FMath::RoundToInt(22.0 / Sim.GetStepSeconds()));
	const FTwinFleetKpi& Kpi = Sim.GetKpi();
	AddInfo(FString::Printf(TEXT("HeadOn: done=%d collisions=%d detours=%d avoid_s=%.2f deadlocks=%d"),
		Kpi.OrdersDone, Kpi.Collisions, Kpi.LocalDetours, Kpi.LocalAvoidanceSeconds, Kpi.Deadlocks));
	TestEqual(TEXT("both head-on orders completed"), Kpi.OrdersDone, 2);
	TestEqual(TEXT("zero collisions"), Kpi.Collisions, 0);
	TestEqual(TEXT("zero deadlocks in free space"), Kpi.Deadlocks, 0);
	TestTrue(TEXT("mutual local avoidance engaged"), Kpi.LocalDetours > 0 && Kpi.LocalAvoidanceSeconds > 0.05);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinAmrV2TempPalletDetourTest, "AmrFleetTwin.TwinFleet.AmrV2.TempPalletLocalDetour",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTwinAmrV2TempPalletDetourTest::RunTest(const FString& Parameters)
{
	const FString PalletJson = FString(PlazaLayout).Replace(TEXT("\"racks\": []"),
		TEXT("\"racks\": [], \"dynamic_obstacles\": [{\"id\": \"TP1\", \"center\": [0, 0], \"size\": [1.2, 1.2], \"height\": 1.0, \"active_from_s\": 0.0, \"active_to_s\": 100.0}]"));
	FTwinLayout Layout;
	FTwinRobotSpec Spec;
	FString Errors;
	if (!FTwinLayout::Parse(PalletJson, TEXT("pallet"), Layout, Errors) || !LoadV2Spec(*this, Spec))
	{
		AddError(Errors);
		return false;
	}
	FTwinFleetConfig Config;
	Config.NavMode = ETwinNavMode::HybridAmr;
	Config.SafetyMode = ETwinSafetyMode::SpeedLinked;

	FTwinFleetSim Sim;
	Sim.Setup(Layout, Spec, Config);
	const int32 R0 = Sim.AddRobot(Layout.FindNode(TEXT("W")));
	FTwinTask MoveE;
	MoveE.Kind = ETwinTaskKind::Move;
	MoveE.Node = Layout.FindNode(TEXT("E"));
	Sim.SubmitOrder(TEXT("detour_0"), {MoveE}, 1, TEXT(""), R0);

	Sim.StepN(FMath::RoundToInt(22.0 / Sim.GetStepSeconds()));
	const FTwinFleetKpi& Kpi = Sim.GetKpi();
	AddInfo(FString::Printf(TEXT("PalletDetour: done=%d detours=%d avoid_s=%.2f"),
		Kpi.OrdersDone, Kpi.LocalDetours, Kpi.LocalAvoidanceSeconds));
	TestEqual(TEXT("robot bypassed temp pallet and arrived"), Kpi.OrdersDone, 1);
	TestTrue(TEXT("local detour occurred around temp pallet"), Kpi.LocalDetours > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinAmrV2CongestionRerouteTest, "AmrFleetTwin.TwinFleet.AmrV2.CongestionDynamicReroute",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTwinAmrV2CongestionRerouteTest::RunTest(const FString& Parameters)
{
	// Narrow blocked corridor W-M-E forces reroute through upper bypass W-U-V-E.
	const TCHAR NarrowBlockLayout[] = TEXT(R"({
		"format": "amrtwin-layout", "format_version": 1, "id": "reroute_v2",
		"bounds": {"center": [0, 0], "size": [24, 18]},
		"racks": [],
		"nodes": [
			{"id": "W", "x": -6, "y": 0, "kind": "park", "heading_deg": 0},
			{"id": "M", "x": 0, "y": 0, "kind": "waypoint"},
			{"id": "E", "x": 6, "y": 0, "kind": "park"},
			{"id": "U", "x": -6, "y": 4, "kind": "waypoint"},
			{"id": "V", "x": 6, "y": 4, "kind": "waypoint"}
		],
		"edges": [
			{"a": "W", "b": "M", "lane": "single", "corridor": "C1", "corridor_tolerance": 0.0},
			{"a": "M", "b": "E", "lane": "single", "corridor": "C1", "corridor_tolerance": 0.0},
			{"a": "W", "b": "U"}, {"a": "U", "b": "V"}, {"a": "V", "b": "E"}
		],
		"dynamic_obstacles": [
			{"id": "BLK", "center": [0, 0], "size": [1.5, 1.5], "height": 1.0, "active_from_s": 2.0, "active_to_s": 100.0}
		]
	})");
	FTwinLayout Layout;
	FTwinRobotSpec Spec;
	FString Errors;
	if (!FTwinLayout::Parse(NarrowBlockLayout, TEXT("reroute"), Layout, Errors) || !LoadV2Spec(*this, Spec))
	{
		AddError(Errors);
		return false;
	}
	FTwinFleetConfig Config;
	Config.NavMode = ETwinNavMode::HybridAmr;
	Config.SafetyMode = ETwinSafetyMode::SpeedLinked;

	FTwinFleetSim Sim;
	Sim.Setup(Layout, Spec, Config);
	const int32 R0 = Sim.AddRobot(Layout.FindNode(TEXT("W")));
	FTwinTask MoveE;
	MoveE.Kind = ETwinTaskKind::Move;
	MoveE.Node = Layout.FindNode(TEXT("E"));
	Sim.SubmitOrder(TEXT("reroute_0"), {MoveE}, 1, TEXT(""), R0);

	Sim.StepN(FMath::RoundToInt(45.0 / Sim.GetStepSeconds()));
	const FTwinFleetKpi& Kpi = Sim.GetKpi();
	const FTwinFleetRobot& R = Sim.GetRobots()[0];
	AddInfo(FString::Printf(TEXT("DynamicReroute: done=%d reroutes=%d pos=(%.2f,%.2f) seg=%d mode=%d safety=%d"),
		Kpi.OrdersDone, Kpi.DynamicReroutes, R.State.X, R.State.Y, R.Follower.GetSegment(),
		static_cast<int32>(R.Follower.GetMode()), static_cast<int32>(R.Safety.State)));
	TestEqual(TEXT("rerouted order arrived at E"), Kpi.OrdersDone, 1);
	TestTrue(TEXT("dynamic reroute triggered around blocked corridor"), Kpi.DynamicReroutes > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinAmrV2DeterminismTest, "AmrFleetTwin.TwinFleet.AmrV2.DeterminismHash",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTwinAmrV2DeterminismTest::RunTest(const FString& Parameters)
{
	FTwinLayout Layout;
	FTwinRobotSpec Spec;
	FString Errors;
	if (!FTwinLayout::Parse(PlazaLayout, TEXT("plaza"), Layout, Errors) || !LoadV2Spec(*this, Spec))
	{
		AddError(Errors);
		return false;
	}
	auto RunOnce = [&]()
	{
		FTwinFleetConfig Config;
		Config.NavMode = ETwinNavMode::HybridAmr;
		Config.SafetyMode = ETwinSafetyMode::SpeedLinked;
		Config.Seed = 7;
		FTwinFleetSim Sim;
		Sim.Setup(Layout, Spec, Config);
		const int32 R0 = Sim.AddRobot(Layout.FindNode(TEXT("W")));
		const int32 R1 = Sim.AddRobot(Layout.FindNode(TEXT("E")));
		FTwinTask T0{ETwinTaskKind::Move, Layout.FindNode(TEXT("E")), 0.0};
		FTwinTask T1{ETwinTaskKind::Move, Layout.FindNode(TEXT("W")), 0.0};
		Sim.SubmitOrder(TEXT("d0"), {T0}, 1, TEXT(""), R0);
		Sim.SubmitOrder(TEXT("d1"), {T1}, 1, TEXT(""), R1);
		Sim.StepN(FMath::RoundToInt(20.0 / Sim.GetStepSeconds()));
		return Sim.TrajectoryHash();
	};
	TestEqual(TEXT("HybridAmr deterministic hash across identical runs"), RunOnce(), RunOnce());
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinAmrV2BatteryOpportunityTest, "AmrFleetTwin.TwinFleet.AmrV2.BatteryAndOpportunityCharging",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTwinAmrV2BatteryOpportunityTest::RunTest(const FString& Parameters)
{
	FTwinLayout Layout;
	FTwinRobotSpec ToteSpec;
	FString Errors;
	if (!FTwinLayout::LoadFile(TwinPaths::ResolveProjectPath(TEXT("layouts/f1_factory_warehouse.json")), Layout, Errors)
		|| !FTwinRobotSpec::LoadFile(TwinPaths::ResolveProjectPath(TEXT("robots/amr_tote.json")), ToteSpec, Errors))
	{
		AddError(Errors);
		return false;
	}
	FTwinFleetConfig Config;
	Config.NavMode = ETwinNavMode::HybridAmr;
	Config.ChargePolicy = ETwinChargePolicy::Opportunity;
	Config.BatteryDrainScale = 180.0; // Accelerated scale so opportunity charge triggers and charges within test window.
	Config.Traffic.bEnabled = true;

	FTwinFleetSim Sim;
	Sim.Setup(Layout, ToteSpec, Config);
	const TArray<int32> Waypoints = Layout.NodesOfKind(TEXT("waypoint"));
	TestTrue(TEXT("factory layout has waypoints"), Waypoints.Num() > 0);
	const int32 R0 = Sim.AddRobot(Waypoints[0], 0);
	TestTrue(TEXT("robot added"), R0 == 0);

	Sim.StepN(FMath::RoundToInt(120.0 / Sim.GetStepSeconds()));
	const FTwinFleetKpi& Kpi = Sim.GetKpi();
	const FTwinFleetRobot& Robot = Sim.GetRobots()[0];
	AddInfo(FString::Printf(TEXT("BatteryOpportunity: charging_s=%.2f soc=%.3f robot_charge_s=%.2f activity=%s node=%s"),
		Kpi.ChargingSeconds, Robot.BatterySoc, Robot.ChargingSeconds, LexToString(Robot.Activity), *Layout.Nodes[Robot.Node].Id));
	TestTrue(TEXT("opportunity charging engaged and logged > 0 s"), Kpi.ChargingSeconds > 0.5 && Robot.ChargingSeconds > 0.5);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinAmrV2CellJitStarvationTest, "AmrFleetTwin.TwinFleet.AmrV2.ProductionCellJitAndStarvation",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTwinAmrV2CellJitStarvationTest::RunTest(const FString& Parameters)
{
	FTwinLayout Layout;
	FTwinRobotSpec ToteSpec;
	FString Errors;
	if (!FTwinLayout::LoadFile(TwinPaths::ResolveProjectPath(TEXT("layouts/f1_factory_warehouse.json")), Layout, Errors)
		|| !FTwinRobotSpec::LoadFile(TwinPaths::ResolveProjectPath(TEXT("robots/amr_tote.json")), ToteSpec, Errors))
	{
		AddError(Errors);
		return false;
	}
	FTwinFleetConfig Config;
	Config.NavMode = ETwinNavMode::HybridAmr;
	Config.DispatchPolicy = ETwinDispatchPolicy::SmartFms;
	Config.bFactoryJitDemand = true;
	Config.SaturateQueue = 2;

	// Case A: zero robots -> cells consume initial buffer down to 0 and record LineStarvation.
	FTwinFleetSim StarveSim;
	StarveSim.Setup(Layout, ToteSpec, Config);
	StarveSim.StepN(FMath::RoundToInt(140.0 / StarveSim.GetStepSeconds()));
	TestTrue(TEXT("starved cells record LineStarvationEvents"), StarveSim.GetKpi().LineStarvationEvents > 0);
	TestTrue(TEXT("starved cells accumulate LineStarvationSeconds"), StarveSim.GetKpi().LineStarvationSeconds > 1.0);

	// Case B: with fleet -> JIT orders get fulfilled cleanly across the 80x50m floor.
	FTwinFleetSim FulfillSim;
	FulfillSim.Setup(Layout, ToteSpec, Config);
	for (const int32 Start : FulfillSim.StartNodes(4))
	{
		FulfillSim.AddRobot(Start, 0);
	}
	FulfillSim.StepN(FMath::RoundToInt(180.0 / FulfillSim.GetStepSeconds()));
	AddInfo(FString::Printf(TEXT("CellJit: created=%d done=%d failed=%d starve_events_empty=%d"),
		FulfillSim.GetKpi().OrdersCreated, FulfillSim.GetKpi().OrdersDone, FulfillSim.GetKpi().OrdersFailed, StarveSim.GetKpi().LineStarvationEvents));
	TestTrue(TEXT("factory JIT generates & finishes orders"), FulfillSim.GetKpi().OrdersCreated > 2 && FulfillSim.GetKpi().OrdersDone > 0);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinAmrV2DoorInterlockTest, "AmrFleetTwin.TwinFleet.AmrV2.AutomaticDoorInterlock",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTwinAmrV2DoorInterlockTest::RunTest(const FString& Parameters)
{
	FTwinLayout Layout;
	FTwinRobotSpec ToteSpec;
	FString Errors;
	if (!FTwinLayout::LoadFile(TwinPaths::ResolveProjectPath(TEXT("layouts/f1_factory_warehouse.json")), Layout, Errors)
		|| !FTwinRobotSpec::LoadFile(TwinPaths::ResolveProjectPath(TEXT("robots/amr_tote.json")), ToteSpec, Errors))
	{
		AddError(Errors);
		return false;
	}
	FTwinFleetConfig Config;
	Config.NavMode = ETwinNavMode::HybridAmr;
	FTwinFleetSim Sim;
	Sim.Setup(Layout, ToteSpec, Config);
	TestTrue(TEXT("f1_factory_warehouse has automatic doors"), Sim.GetDoors().Num() > 0 && Sim.GetCells().Num() >= 4);

	const int32 DoorNode = Sim.GetDoors()[0].Node;
	const TArray<int32> Pickups = Layout.NodesOfKind(TEXT("pickup"));
	TestTrue(TEXT("valid door & pickup nodes"), DoorNode != INDEX_NONE && Pickups.Num() > 0);
	const int32 R0 = Sim.AddRobot(Pickups[0], 0);
	Sim.SubmitOrder(TEXT("cross_door"), {FTwinTask{ETwinTaskKind::Move, DoorNode, 0.0}}, 2, TEXT("door_test"), R0);

	bool bSawOpeningOrOpen = false;
	const int32 Steps = FMath::RoundToInt(90.0 / Sim.GetStepSeconds());
	for (int32 s = 0; s < Steps; ++s)
	{
		Sim.Step();
		if (Sim.GetDoors()[0].State == ETwinDoorState::Opening || Sim.GetDoors()[0].State == ETwinDoorState::Open)
		{
			bSawOpeningOrOpen = true;
		}
	}
	TestTrue(TEXT("door transitioned to Opening/Open on approach"), bSawOpeningOrOpen);
	TestEqual(TEXT("cross-door move completed cleanly"), Sim.GetKpi().OrdersDone, 1);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinAmrV2SmartFmsOperatorTest, "AmrFleetTwin.TwinFleet.AmrV2.SmartFmsCapabilityAndOperatorCommands",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTwinAmrV2SmartFmsOperatorTest::RunTest(const FString& Parameters)
{
	FTwinLayout Layout;
	FTwinRobotSpec ToteSpec;
	FTwinRobotSpec PalletSpec;
	FString Errors;
	if (!FTwinLayout::LoadFile(TwinPaths::ResolveProjectPath(TEXT("layouts/f1_factory_warehouse.json")), Layout, Errors)
		|| !FTwinRobotSpec::LoadFile(TwinPaths::ResolveProjectPath(TEXT("robots/amr_tote.json")), ToteSpec, Errors)
		|| !FTwinRobotSpec::LoadFile(TwinPaths::ResolveProjectPath(TEXT("robots/amr_pallet.json")), PalletSpec, Errors))
	{
		AddError(Errors);
		return false;
	}
	FTwinFleetConfig Config;
	Config.NavMode = ETwinNavMode::HybridAmr;
	Config.DispatchPolicy = ETwinDispatchPolicy::SmartFms;
	Config.ChargePolicy = ETwinChargePolicy::CriticalOnly;

	FTwinFleetSim Sim;
	Sim.Setup(Layout, TArray<FTwinRobotSpec>{ToteSpec, PalletSpec}, Config);
	const TArray<int32> Starts = Sim.StartNodes(2);
	const int32 R0 = Sim.AddRobot(Starts[0], 0); // tote
	const int32 R1 = Sim.AddRobot(Starts[1], 1); // pallet
	const TArray<int32> Stations = Layout.NodesOfKind(TEXT("station"));
	const TArray<int32> Pickups = Layout.NodesOfKind(TEXT("pickup"));
	TestTrue(TEXT("pickups & stations exist"), Pickups.Num() > 0 && Stations.Num() > 0);

	TArray<FTwinTask> PalletTasks{FTwinTask{ETwinTaskKind::Pickup, Pickups[0], 1.0}, FTwinTask{ETwinTaskKind::Drop, Stations[0], 1.0}};
	const int32 PalletOrder = Sim.SubmitOrder(TEXT("pallet_only"), PalletTasks, 2, TEXT("transport"), INDEX_NONE, TEXT("pallet"));
	Sim.StepN(5);
	TestEqual(TEXT("pallet-capability order dispatched only to pallet robot"), Sim.GetOrders()[PalletOrder].Robot, R1);
	TestEqual(TEXT("tote robot left idle for incompatible order"), Sim.GetRobots()[R0].Activity, ETwinRobotActivity::Idle);

	TestTrue(TEXT("pause R1 succeeds"), Sim.SetRobotPaused(R1, true));
	TestTrue(TEXT("paused R1 stopped moving"), Sim.GetRobots()[R1].bPaused);
	TestTrue(TEXT("fault inject R0 succeeds"), Sim.SetRobotFault(R0, true));
	TestEqual(TEXT("R0 enters Fault state"), Sim.GetRobots()[R0].Activity, ETwinRobotActivity::Fault);
	TestTrue(TEXT("fault clear R0 succeeds"), Sim.SetRobotFault(R0, false));
	TestTrue(TEXT("send R0 to charge succeeds"), Sim.SendRobotToCharge(R0));
	TestTrue(TEXT("maintenance zone toggle succeeds"), Sim.SetMaintenanceZoneActive(TEXT("maint_north"), true));
	TestTrue(TEXT("urgent JIT button succeeds"), Sim.SubmitUrgentCellJit(FString()));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinAmrV2Vda5050LinkTest, "AmrFleetTwin.TwinFleet.AmrV2.Vda5050InstantActions",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::EngineFilter)

bool FTwinAmrV2Vda5050LinkTest::RunTest(const FString& Parameters)
{
	FTwinLayout Layout;
	FTwinRobotSpec ToteSpec;
	FString Errors;
	if (!FTwinLayout::LoadFile(TwinPaths::ResolveProjectPath(TEXT("layouts/f1_factory_warehouse.json")), Layout, Errors)
		|| !FTwinRobotSpec::LoadFile(TwinPaths::ResolveProjectPath(TEXT("robots/amr_tote.json")), ToteSpec, Errors))
	{
		AddError(Errors);
		return false;
	}
	FTwinFleetConfig Config;
	Config.NavMode = ETwinNavMode::HybridAmr;
	FTwinFleetSim Sim;
	Sim.Setup(Layout, ToteSpec, Config);
	Sim.AddRobot(Sim.StartNodes(1)[0], 0);

	FTwinFleetLink DefaultLink;
	DefaultLink.Reset();
	TestEqual(TEXT("v1 default subscription filter parity preserved"), DefaultLink.SubscriptionFilters().Num(), 1);

	FTwinFleetLink::FSettings S;
	S.bEnableControlTopics = true;
	FTwinFleetLink Link;
	Link.Reset(S);
	TestTrue(TEXT("v2 link subscribes to control + VDA 5050 topics"), Link.SubscriptionFilters().Num() >= 5);

	TArray<FTwinLinkMessage> Out;
	Link.HandleInbound(Sim, TEXT("vda5050/v2/twinfleet/AMR-01/instantActions"),
		TEXT("{\"actions\":[{\"actionType\":\"startPause\"}]}"), Out);
	Sim.Step();
	TestTrue(TEXT("VDA 5050 startPause pauses AMR-01"), Sim.GetRobots()[0].bPaused);
	TestTrue(TEXT("VDA 5050 emits state telemetry"), Out.Num() > 0 && Out.Last().Topic.EndsWith(TEXT("/AMR-01/state")));

	Out.Reset();
	Link.HandleInbound(Sim, TEXT("amrtwin/v1/robot/command"),
		TEXT("{\"request_id\":\"r1\",\"robot\":\"AMR-01\",\"command\":\"resume\"}"), Out);
	Sim.Step();
	TestFalse(TEXT("ACS resume clears pause on AMR-01"), Sim.GetRobots()[0].bPaused);
	TestTrue(TEXT("ACS command emits ack"), Out.Num() > 0 && Out.Last().Topic == TEXT("amrtwin/v1/robot/command/ack"));

	Out.Reset();
	Link.HandleInbound(Sim, TEXT("amrtwin/v1/zone/control"),
		TEXT("{\"request_id\":\"z1\",\"zone_id\":\"maint_north\",\"kind\":\"maintenance\",\"active\":true}"), Out);
	TestTrue(TEXT("Zone control activates maint_north"), Sim.IsMaintenanceZoneActive(TEXT("maint_north")));
	return true;
}

#endif
