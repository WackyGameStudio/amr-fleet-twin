#include "Misc/AutomationTest.h"
#include "TwinFleetScenario.h"
#include "TwinFleetSim.h"
#include "TwinLayout.h"
#include "TwinSafetyField.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	/** Straight two-way line L - M - R with a dead-end side spot U off M (12 m long, no corridors). */
	const TCHAR LineLayout[] = TEXT(R"({
		"format": "amrtwin-layout", "format_version": 1, "id": "line",
		"bounds": {"center": [0, 0], "size": [20, 12]},
		"racks": [],
		"nodes": [{"id": "L", "x": -6, "y": 0}, {"id": "M", "x": 0, "y": 0}, {"id": "R", "x": 6, "y": 0}, {"id": "U", "x": 0, "y": 4}],
		"edges": [{"a": "L", "b": "M"}, {"a": "M", "b": "R"}, {"a": "M", "b": "U"}]
	})");

	/** Two robots swap ends of the line. */
	FTwinFleetSim RunSwap(FAutomationTestBase& Test, bool bTraffic, ETwinSafetyMode Safety, double Seconds)
	{
		FTwinLayout Layout;
		FString Errors;
		Test.TestTrue(TEXT("line layout parses: ") + Errors, FTwinLayout::Parse(LineLayout, TEXT("line"), Layout, Errors));
		FTwinFleetConfig Config;
		Config.Traffic.bEnabled = bTraffic;
		Config.SafetyMode = Safety;
		FTwinFleetSim Sim;
		Sim.Setup(Layout, FTwinRobotSpec(), Config);
		const int32 L = Layout.FindNode(TEXT("L"));
		const int32 R = Layout.FindNode(TEXT("R"));
		Sim.AddRobot(L);
		Sim.AddRobot(R);
		Sim.SubmitOrder(TEXT("east"), {FTwinTask{ETwinTaskKind::Move, R, 0.0}}, 0, FString(), 0);
		Sim.SubmitOrder(TEXT("west"), {FTwinTask{ETwinTaskKind::Move, L, 0.0}}, 0, FString(), 1);
		Sim.StepN(FMath::RoundToInt(Seconds / Sim.GetStepSeconds()));
		return Sim;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinSafetyFieldTest, "AmrFleetTwin.TwinFleet.Safety.FieldsAndStateMachine",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinSafetyFieldTest::RunTest(const FString& Parameters)
{
	FTwinSafetyParams Params; // 25 Hz scanner, reaction 0.1 s, margin 0.1 m, bands 0.2 .. 1.2 m/s
	FTwinSafetyFieldSet Fields;
	Fields.Build(Params, 0.7, 0.5, 1.0);
	TestEqual(TEXT("six speed bands + rotation"), Fields.GetFields().Num(), 7);

	// Top band: protective = 1.2 * (0.1 + 0.04) + 1.2^2 / 2 + 0.1 = 0.988 m ahead of the front (x = 0.35).
	const FTwinSafetyField& Top = Fields.GetField(5);
	TestNearlyEqual(TEXT("protective length at 1.2 m/s"), Top.Protective.Max.X, 0.35 + 0.988, 1e-9);
	TestNearlyEqual(TEXT("warning adds v * 1 s"), Top.Warning.Max.X, 0.35 + 0.988 + 1.2, 1e-9);
	TestNearlyEqual(TEXT("width = robot + 2 x 0.1"), Top.Protective.Max.Y - Top.Protective.Min.Y, 0.7, 1e-9);
	TestTrue(TEXT("fields grow with speed"), Fields.GetField(0).Protective.Max.X < Fields.GetField(3).Protective.Max.X);

	TestEqual(TEXT("standing still: smallest band"), Fields.SelectBand(0.0, 0.0, ETwinSafetyMode::SpeedLinked), 0);
	TestEqual(TEXT("0.5 m/s: band <= 0.6"), Fields.SelectBand(0.5, 0.0, ETwinSafetyMode::SpeedLinked), 2);
	TestEqual(TEXT("fixed large: always the top band"), Fields.SelectBand(0.1, 0.0, ETwinSafetyMode::FixedLarge), 5);
	TestTrue(TEXT("turning on the spot: rotation field"), Fields.IsRotationBand(Fields.SelectBand(0.0, 1.0, ETwinSafetyMode::SpeedLinked)));
	TestNearlyEqual(TEXT("rotation field covers the swept footprint"), Fields.GetField(6).Protective.Max.X, 0.5 * FMath::Sqrt(0.74) + 0.1, 1e-9);

	// State machine with a box 0.6 m ahead (inside the protective field of band 3, outside band 0's).
	FTwinSafetyMonitor Monitor;
	FTwinLaserScan Scan;
	// Face 0.7 m ahead: inside band 3's protective field (0.882), outside band 0's (0.498) but inside its warning field (0.85).
	const TArray<FTwinScanObstacle> Box = {FTwinScanObstacle::MakeBox(FVector2D(0.95, 0.0), FVector2D(0.25, 0.25), 0.0, 9)};
	TwinScan2D::Scan(Params.Scanner, FVector2D::ZeroVector, 0.0, Box, 4.0, INDEX_NONE, Scan);
	Monitor.Evaluate(Scan, FVector2D::ZeroVector, 0.0, Fields.GetField(3));
	TestTrue(TEXT("box in the protective field"), Monitor.bProtectiveHit && Monitor.Intruders == TArray<int32>({9}));
	TestEqual(TEXT("stop"), Monitor.Step(0.02, Params), 0.0);
	TestEqual(TEXT("protective state"), Monitor.State, ETwinSafetyState::Protective);

	Monitor.Evaluate(Scan, FVector2D::ZeroVector, 0.0, Fields.GetField(0));
	TestTrue(TEXT("small field: warning only"), !Monitor.bProtectiveHit && Monitor.bWarningHit);
	TestEqual(TEXT("still stopped before the restart delay"), Monitor.Step(0.5, Params), 0.0);
	TestNearlyEqual(TEXT("restarts slowed after 1 s clear"), Monitor.Step(0.6, Params), Params.WarningSpeed, 1e-9);
	TestEqual(TEXT("warning state"), Monitor.State, ETwinSafetyState::Warning);

	FTwinLaserScan Empty;
	TwinScan2D::Scan(Params.Scanner, FVector2D::ZeroVector, 0.0, TArray<FTwinScanObstacle>(), 4.0, INDEX_NONE, Empty);
	Monitor.Evaluate(Empty, FVector2D::ZeroVector, 0.0, Fields.GetField(0));
	TestTrue(TEXT("clear: no cap"), Monitor.Step(0.02, Params) > 100.0 && Monitor.State == ETwinSafetyState::Clear);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinSafetyHeadOnTest, "AmrFleetTwin.TwinFleet.Safety.HeadOnWithAndWithoutTrafficControl",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinSafetyHeadOnTest::RunTest(const FString& Parameters)
{
	// No traffic control, no scanner: the robots drive through each other.
	{
		const FTwinFleetSim Sim = RunSwap(*this, false, ETwinSafetyMode::Off, 120.0);
		TestTrue(TEXT("ghosts overlap"), Sim.GetKpi().Collisions > 0);
	}
	// Scanner only: both stop nose to nose, an operator moves one aside after 30 s, then both finish.
	{
		const FTwinFleetSim Sim = RunSwap(*this, false, ETwinSafetyMode::SpeedLinked, 300.0);
		const FTwinFleetKpi& Kpi = Sim.GetKpi();
		AddInfo(FString::Printf(TEXT("scanner only: stops %d, interventions %d, min distance %.2f m, done %d"),
			Kpi.ProtectiveStops, Kpi.Interventions, Kpi.MinCenterDistance, Kpi.OrdersDone));
		TestEqual(TEXT("no overlap"), Kpi.Collisions, 0);
		TestTrue(TEXT("protective stops"), Kpi.ProtectiveStops >= 2);
		TestEqual(TEXT("one intervention"), Kpi.Interventions, 1);
		TestEqual(TEXT("both orders done"), Kpi.OrdersDone, 2);
		TestTrue(TEXT("kept apart (centre distance > robot length)"), Kpi.MinCenterDistance > 0.7);
	}
	// Traffic control: the deadlock is resolved by stepping aside into U, no stop, no intervention.
	{
		const FTwinFleetSim Sim = RunSwap(*this, true, ETwinSafetyMode::SpeedLinked, 300.0);
		const FTwinFleetKpi& Kpi = Sim.GetKpi();
		TestEqual(TEXT("no overlap"), Kpi.Collisions, 0);
		TestTrue(TEXT("deadlock detected"), Kpi.Deadlocks >= 1);
		TestEqual(TEXT("no intervention"), Kpi.Interventions, 0);
		TestEqual(TEXT("both orders done"), Kpi.OrdersDone, 2);
	}
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinScenarioTest, "AmrFleetTwin.TwinFleet.Scenario.ParseOverrideAndScriptedOrders",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinScenarioTest::RunTest(const FString& Parameters)
{
	const FString Text = TEXT(R"({
		"format": "amrtwin-scenario", "format_version": 1, "id": "scripted",
		"layout": "layouts/w1_base.json", "robots": 1, "duration_s": 600, "seed": 4,
		"traffic": {"enabled": true}, "safety": {"mode": "fixed_large"},
		"demand": {"mode": "none"},
		"orders": [{"id": "late", "at_s": 20, "macro": "transport", "from": "A0_2", "to": "S0"},
		           {"id": "first", "tasks": [{"kind": "move", "node": "W4"}, {"kind": "wait", "s": 3}]}]
	})");
	FTwinScenario Scenario;
	FString Errors;
	if (!TestTrue(TEXT("parses: ") + Errors, FTwinScenario::Parse(Text, TEXT("scripted"), Scenario, Errors)))
	{
		return false;
	}
	TestEqual(TEXT("safety mode"), Scenario.Config.SafetyMode, ETwinSafetyMode::FixedLarge);
	TestFalse(TEXT("no saturated demand"), Scenario.bSaturate);
	TestEqual(TEXT("two orders"), Scenario.Orders.Num(), 2);

	FTwinScenario Overridden = Scenario;
	TestTrue(TEXT("command line overrides"), Overridden.ApplyCommandLine(TEXT("-AmrSafety=off -AmrSeed=9 -AmrLayout=w1_loop"), TEXT("Amr"), Errors));
	TestTrue(TEXT("overridden values"), Overridden.Config.SafetyMode == ETwinSafetyMode::Off && Overridden.Config.Seed == 9
		&& Overridden.LayoutPath == TEXT("layouts/w1_loop.json"));
	TestFalse(TEXT("bad override rejected"), Overridden.ApplyCommandLine(TEXT("-AmrTraffic=maybe"), TEXT("Amr"), Errors));

	FTwinScenario Broken;
	TestFalse(TEXT("unknown safety mode rejected"), FTwinScenario::Parse(Text.Replace(TEXT("fixed_large"), TEXT("loud")), TEXT("broken"), Broken, Errors));
	TestTrue(TEXT("error names the field"), Errors.Contains(TEXT("$.safety.mode")));

	FTwinFleetSim Sim;
	if (!TestTrue(TEXT("instantiates: ") + Errors, Scenario.Instantiate(Sim, Errors)))
	{
		return false;
	}
	Sim.StepN(10 * 50);
	TestEqual(TEXT("only the immediate order before 20 s"), Sim.GetOrders().Num(), 1);
	Sim.StepN(590 * 50);
	TestEqual(TEXT("scripted order released"), Sim.GetOrders().Num(), 2);
	int32 Done = 0;
	for (const FTwinOrder& Order : Sim.GetOrders())
	{
		Done += Order.State == ETwinOrderState::Done ? 1 : 0;
	}
	TestEqual(TEXT("both scripted orders done"), Done, 2);
	TestTrue(TEXT("KPI names the scenario"), Sim.KpiJson().Contains(TEXT("\"scenario\": \"scripted\"")));
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
