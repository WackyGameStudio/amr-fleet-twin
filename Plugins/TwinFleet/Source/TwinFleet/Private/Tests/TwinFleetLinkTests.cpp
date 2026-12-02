#include "Dom/JsonObject.h"
#include "Misc/AutomationTest.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "TwinFleetLink.h"
#include "TwinFleetSim.h"

#if WITH_DEV_AUTOMATION_TESTS

namespace
{
	TSharedPtr<FJsonObject> ParseJson(const FString& Text)
	{
		TSharedPtr<FJsonObject> Root;
		const TSharedRef<TJsonReader<TCHAR>> Reader = TJsonReaderFactory<TCHAR>::Create(Text);
		FJsonSerializer::Deserialize(Reader, Root);
		return Root;
	}

	const FTwinLinkMessage* FindTopic(const TArray<FTwinLinkMessage>& Messages, const FString& Topic)
	{
		return Messages.FindByPredicate([&Topic](const FTwinLinkMessage& M) { return M.Topic == Topic; });
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinFleetLinkOrdersTest, "AmrFleetTwin.TwinFleet.Link.OrdersAckDedupAndValidation",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinFleetLinkOrdersTest::RunTest(const FString& Parameters)
{
	FTwinFleetSim Sim;
	FString Error;
	if (!TestTrue(TEXT("setup"), Sim.Setup(TEXT("layouts/w1_base.json"), TEXT("robots/amr_small.json"), FTwinFleetConfig(), Error)))
	{
		return false;
	}
	const FTwinLayout& Layout = Sim.GetLayout();
	Sim.AddRobot(Layout.FindNode(TEXT("D0")));
	Sim.AddRobot(Layout.FindNode(TEXT("D1")));
	FTwinFleetLink Link;
	Link.Reset();
	TestEqual(TEXT("subscribes to order submissions"), Link.SubscriptionFilters(), TArray<FString>{TEXT("amrtwin/v1/orders/submit")});
	const FString Submit = TEXT("amrtwin/v1/orders/submit");

	// Valid order -> accepted ack, order in the sim under the external id.
	TArray<FTwinLinkMessage> Out;
	Link.HandleInbound(Sim, Submit, TEXT(R"({"schema_version": 1, "order_id": "wms-1", "type": "transport", "from": "A1_3", "to": "S1", "priority": 2})"), Out);
	const FTwinLinkMessage* Ack = FindTopic(Out, TEXT("amrtwin/v1/orders/wms-1/ack"));
	if (!TestNotNull(TEXT("ack published"), Ack))
	{
		return false;
	}
	TestEqual(TEXT("ack QoS 1"), Ack->QoS, static_cast<uint8>(1));
	const TSharedPtr<FJsonObject> AckJson = ParseJson(Ack->Payload);
	TestEqual(TEXT("accepted"), AckJson->GetStringField(TEXT("result")), FString(TEXT("accepted")));
	TestEqual(TEXT("header schema"), static_cast<int32>(AckJson->GetNumberField(TEXT("schema_version"))), 1);
	TestTrue(TEXT("header wall time"), AckJson->HasField(TEXT("wall_time")));
	if (TestEqual(TEXT("one order"), Sim.GetOrders().Num(), 1))
	{
		TestEqual(TEXT("external id kept"), Sim.GetOrders()[0].Id, FString(TEXT("wms-1")));
		TestEqual(TEXT("priority"), Sim.GetOrders()[0].Priority, 2);
		TestEqual(TEXT("transport = pickup + drop"), Sim.GetOrders()[0].Tasks.Num(), 2);
	}

	// Same id again (sender retry): the first ack again, no second order.
	TArray<FTwinLinkMessage> Retry;
	Link.HandleInbound(Sim, Submit, TEXT(R"({"order_id": "wms-1", "type": "transport", "from": "A1_3", "to": "S1"})"), Retry);
	TestEqual(TEXT("duplicate answered once"), Retry.Num(), 1);
	TestEqual(TEXT("duplicate gets the same ack"), Retry.Num() == 1 ? Retry[0].Payload : FString(), Ack->Payload);
	TestEqual(TEXT("still one order"), Sim.GetOrders().Num(), 1);
	TestEqual(TEXT("duplicate counted"), Link.GetStats().Duplicates, 1);

	// Invalid: every problem in one rejection, nothing reaches the sim.
	TArray<FTwinLinkMessage> Bad;
	Link.HandleInbound(Sim, Submit, TEXT(R"({"order_id": "wms-2", "type": "transport", "from": "ZZ9", "to": "S1", "robot": "AMR-99"})"), Bad);
	const FTwinLinkMessage* Reject = FindTopic(Bad, TEXT("amrtwin/v1/orders/wms-2/ack"));
	if (TestNotNull(TEXT("rejection published"), Reject))
	{
		const TSharedPtr<FJsonObject> Json = ParseJson(Reject->Payload);
		TestEqual(TEXT("rejected"), Json->GetStringField(TEXT("result")), FString(TEXT("rejected")));
		const FString Reason = Json->GetStringField(TEXT("reason"));
		TestTrue(TEXT("reason names the node"), Reason.Contains(TEXT("ZZ9")));
		TestTrue(TEXT("reason names the robot"), Reason.Contains(TEXT("AMR-99")));
	}
	TArray<FTwinLinkMessage> BadId;
	Link.HandleInbound(Sim, Submit, TEXT(R"({"order_id": "a/b", "type": "move", "to": "S1"})"), BadId);
	TestEqual(TEXT("id with a topic separator is rejected"), BadId.Num() == 1 ? ParseJson(BadId[0].Payload)->GetStringField(TEXT("result")) : FString(), FString(TEXT("rejected")));
	TArray<FTwinLinkMessage> BadType;
	Link.HandleInbound(Sim, Submit, TEXT(R"({"order_id": "wms-3", "type": "teleport", "to": "S1"})"), BadType);
	TestEqual(TEXT("unknown type is rejected"), BadType.Num() == 1 ? ParseJson(BadType[0].Payload)->GetStringField(TEXT("result")) : FString(), FString(TEXT("rejected")));
	TestEqual(TEXT("rejections do not create orders"), Sim.GetOrders().Num(), 1);

	// Malformed or foreign topic: nothing to answer.
	AddExpectedMessagePlain(TEXT("ignoring malformed order"), ELogVerbosity::Warning, EAutomationExpectedMessageFlags::Contains, 2);
	TArray<FTwinLinkMessage> None;
	Link.HandleInbound(Sim, Submit, TEXT("not json"), None);
	Link.HandleInbound(Sim, Submit, TEXT(R"({"type": "move", "to": "S1"})"), None);
	Link.HandleInbound(Sim, TEXT("amrtwin/v1/other"), TEXT(R"({"order_id": "x"})"), None);
	TestEqual(TEXT("no replies"), None.Num(), 0);
	TestEqual(TEXT("malformed counted"), Link.GetStats().Malformed, 2);
	TestEqual(TEXT("foreign topic not counted as received"), Link.GetStats().Received, 7);
	TestEqual(TEXT("accepted"), Link.GetStats().Accepted, 1);
	TestEqual(TEXT("rejected"), Link.GetStats().Rejected, 3);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinFleetLinkProgressTest, "AmrFleetTwin.TwinFleet.Link.StatusStateAndKpi",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinFleetLinkProgressTest::RunTest(const FString& Parameters)
{
	FTwinFleetSim Sim;
	FString Error;
	if (!TestTrue(TEXT("setup"), Sim.Setup(TEXT("layouts/w1_base.json"), TEXT("robots/amr_small.json"), FTwinFleetConfig(), Error)))
	{
		return false;
	}
	const FTwinLayout& Layout = Sim.GetLayout();
	Sim.AddRobot(Layout.FindNode(TEXT("D0")));
	Sim.AddRobot(Layout.FindNode(TEXT("D1")));
	FTwinFleetLink Link;
	Link.Reset();
	TArray<FTwinLinkMessage> Out;
	Link.HandleInbound(Sim, TEXT("amrtwin/v1/orders/submit"), TEXT(R"({"order_id": "wms-7", "from": "A1_3", "to": "S1", "robot": "AMR-02"})"), Out);
	if (!TestEqual(TEXT("one order"), Sim.GetOrders().Num(), 1))
	{
		return false;
	}
	TestEqual(TEXT("default type is transport"), Sim.GetOrders()[0].Macro, FString(TEXT("transport")));
	TestEqual(TEXT("robot by name"), Sim.GetOrders()[0].RequiredRobot, 1);

	// Run the order to completion, collecting every 0.5 s like a game tick would.
	const double Seconds = 300.0;
	const int32 StepsPerCollect = FMath::RoundToInt32(0.5 / Sim.GetStepSeconds());
	for (double T = 0.0; T < Seconds && Sim.GetOrders()[0].State != ETwinOrderState::Done; T += 0.5)
	{
		Sim.StepN(StepsPerCollect);
		Link.Collect(Sim, Out);
	}
	Link.Collect(Sim, Out);
	TestEqual(TEXT("order done"), Sim.GetOrders()[0].State, ETwinOrderState::Done);

	TArray<FString> Statuses;
	int32 States = 0;
	int32 Kpis = 0;
	int32 Events = 0;
	int64 LastSeq = -1;
	bool bSeqIncreasing = true;
	for (const FTwinLinkMessage& Message : Out)
	{
		const TSharedPtr<FJsonObject> Json = ParseJson(Message.Payload);
		if (!TestTrue(FString::Printf(TEXT("%s is JSON"), *Message.Topic), Json.IsValid()))
		{
			continue;
		}
		const int64 Seq = static_cast<int64>(Json->GetNumberField(TEXT("seq")));
		bSeqIncreasing &= Seq > LastSeq;
		LastSeq = Seq;
		if (Message.Topic == TEXT("amrtwin/v1/orders/wms-7/status"))
		{
			Statuses.Add(Json->GetStringField(TEXT("status")));
			if (Statuses.Last() == TEXT("done"))
			{
				TestEqual(TEXT("done by the requested robot"), Json->GetStringField(TEXT("robot")), FString(TEXT("AMR-02")));
				TestTrue(TEXT("done time after assignment"), Json->GetNumberField(TEXT("done_s")) > Json->GetNumberField(TEXT("assigned_s")));
			}
		}
		else if (Message.Topic == TEXT("amrtwin/v1/fleet/state"))
		{
			++States;
			const TArray<TSharedPtr<FJsonValue>>& Robots = Json->GetArrayField(TEXT("robots"));
			TestEqual(TEXT("state lists both robots"), Robots.Num(), 2);
			TestTrue(TEXT("state has a mode"), Robots.Num() > 0 && Robots[0]->AsObject()->HasField(TEXT("mode")));
			TestEqual(TEXT("state QoS 0"), Message.QoS, static_cast<uint8>(0));
		}
		else if (Message.Topic == TEXT("amrtwin/v1/fleet/kpi"))
		{
			++Kpis;
		}
		else if (Message.Topic == TEXT("amrtwin/v1/fleet/events"))
		{
			++Events;
		}
	}
	TestTrue(TEXT("seq strictly increasing"), bSeqIncreasing);
	TestEqual(TEXT("status sequence"), FString::Join(Statuses, TEXT(",")), FString(TEXT("queued,assigned,done")));
	const double SimSeconds = Sim.GetSimTime();
	TestTrue(FString::Printf(TEXT("about 2 state messages per sim second (%d in %.0f s)"), States, SimSeconds),
		FMath::Abs(States - 2.0 * SimSeconds) <= 2.0);
	TestTrue(FString::Printf(TEXT("about 1 KPI message per sim second (%d in %.0f s)"), Kpis, SimSeconds), FMath::Abs(Kpis - SimSeconds) <= 2.0);
	TestEqual(TEXT("every order event published"), Events, 3);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(FTwinFleetLinkScansTest, "AmrFleetTwin.TwinFleet.Link.OptionalScanTelemetry",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FTwinFleetLinkScansTest::RunTest(const FString& Parameters)
{
	FTwinFleetSim Sim;
	FString Error;
	if (!TestTrue(TEXT("setup"), Sim.Setup(TEXT("layouts/w1_base.json"), TEXT("robots/amr_small.json"), FTwinFleetConfig(), Error)))
	{
		return false;
	}
	const FTwinLayout& Layout = Sim.GetLayout();
	Sim.AddRobot(Layout.FindNode(TEXT("D0")));
	Sim.SubmitTransport(Layout.FindNode(TEXT("A1_3")), Layout.FindNode(TEXT("S1")));

	// Default: bPublishScans is false -> no fleet/scans topic, baseline unaffected.
	FTwinFleetLink DefaultLink;
	DefaultLink.Reset();
	Sim.StepN(25);
	TArray<FTwinLinkMessage> DefaultOut;
	DefaultLink.Collect(Sim, DefaultOut);
	TestNull(TEXT("scans disabled by default"), FindTopic(DefaultOut, TEXT("amrtwin/v1/fleet/scans")));

	// Opt-in: emits LaserScan-compatible JSON with finite numbers or null for no-return beams.
	FTwinFleetLink ScanLink;
	FTwinFleetLink::FSettings Settings;
	Settings.bPublishScans = true;
	Settings.ScanHz = 2.0;
	ScanLink.Reset(Settings);
	TArray<FTwinLinkMessage> ScanOut;
	ScanLink.Collect(Sim, ScanOut);
	const FTwinLinkMessage* ScanMsg = FindTopic(ScanOut, TEXT("amrtwin/v1/fleet/scans"));
	if (!TestNotNull(TEXT("scan message published"), ScanMsg))
	{
		return false;
	}
	TestEqual(TEXT("scan QoS 0"), ScanMsg->QoS, static_cast<uint8>(0));
	const TSharedPtr<FJsonObject> Json = ParseJson(ScanMsg->Payload);
	if (!TestTrue(TEXT("valid scan json"), Json.IsValid()))
	{
		return false;
	}
	const TArray<TSharedPtr<FJsonValue>>& Scans = Json->GetArrayField(TEXT("scans"));
	if (TestEqual(TEXT("one robot scan"), Scans.Num(), 1))
	{
		const TSharedPtr<FJsonObject> Entry = Scans[0]->AsObject();
		TestEqual(TEXT("frame_id"), Entry->GetStringField(TEXT("frame_id")), FString(TEXT("amr_0/laser_link")));
		TestTrue(TEXT("ranges non-empty"), Entry->GetArrayField(TEXT("ranges")).Num() > 100);
	}
	return true;
}

#endif // WITH_DEV_AUTOMATION_TESTS
