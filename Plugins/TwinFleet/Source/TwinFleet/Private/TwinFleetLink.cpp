#include "TwinFleetLink.h"

#include "Dom/JsonObject.h"
#include "Dom/JsonValue.h"
#include "Policies/CondensedJsonPrintPolicy.h"
#include "Serialization/JsonReader.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "TwinFleetModule.h"
#include "TwinFleetSim.h"

namespace
{
	double Round3(double Value)
	{
		return FMath::RoundToDouble(Value * 1000.0) / 1000.0;
	}

	FString NodeId(const FTwinFleetSim& Sim, int32 Node)
	{
		return Sim.GetLayout().Nodes.IsValidIndex(Node) ? Sim.GetLayout().Nodes[Node].Id : FString();
	}

	/** Externally visible robot mode: traffic and safety states first, then the activity. */
	const TCHAR* RobotMode(const FTwinFleetSim& Sim, const FTwinFleetRobot& Robot)
	{
		if (Sim.IsWaiting(Robot))
		{
			return TEXT("waiting");
		}
		if (Robot.Follower.IsActive() && Robot.Safety.State == ETwinSafetyState::Protective)
		{
			return TEXT("protective_stop");
		}
		if (Robot.Follower.IsActive() && Robot.Safety.State == ETwinSafetyState::Warning)
		{
			return TEXT("slow");
		}
		switch (Robot.Activity)
		{
		case ETwinRobotActivity::Travel: return TEXT("moving");
		case ETwinRobotActivity::Work: return TEXT("working");
		case ETwinRobotActivity::Return: return TEXT("returning");
		case ETwinRobotActivity::Recover: return TEXT("recovering");
		case ETwinRobotActivity::Charge: return TEXT("charging");
		case ETwinRobotActivity::Paused: return TEXT("paused");
		case ETwinRobotActivity::Fault: return TEXT("fault");
		default: return TEXT("idle");
		}
	}

	void SetNullableString(const TSharedRef<FJsonObject>& Object, const FString& Key, const FString& Value)
	{
		if (Value.IsEmpty())
		{
			Object->SetField(Key, MakeShared<FJsonValueNull>());
		}
		else
		{
			Object->SetStringField(Key, Value);
		}
	}
}

void FTwinFleetLink::Reset(const FSettings& InSettings)
{
	Settings = InSettings;
	Stats = FStats();
	NextSeq = 0;
	NextEventSeq = 0;
	NextStateTime = 0.0;
	NextKpiTime = 0.0;
	NextScanTime = 0.0;
	Acks.Reset();
	External.Reset();
}

TArray<FString> FTwinFleetLink::SubscriptionFilters() const
{
	TArray<FString> Filters{Settings.Prefix + TEXT("/orders/submit")};
	if (Settings.bEnableControlTopics)
	{
		Filters.Add(Settings.Prefix + TEXT("/robot/command"));
		Filters.Add(Settings.Prefix + TEXT("/zone/control"));
		Filters.Add(TEXT("vda5050/v2/twinfleet/+/instantActions"));
		Filters.Add(TEXT("vda5050/v2/twinfleet/+/order"));
	}
	return Filters;
}

TSharedRef<FJsonObject> FTwinFleetLink::Header(const FTwinFleetSim& Sim)
{
	TSharedRef<FJsonObject> Body = MakeShared<FJsonObject>();
	Body->SetNumberField(TEXT("schema_version"), SchemaVersion);
	Body->SetNumberField(TEXT("seq"), static_cast<double>(NextSeq));
	Body->SetNumberField(TEXT("sim_time"), Round3(Sim.GetSimTime()));
	Body->SetStringField(TEXT("wall_time"), FDateTime::UtcNow().ToIso8601());
	return Body;
}

void FTwinFleetLink::Emit(const FString& Topic, const TSharedRef<FJsonObject>& Body, uint8 QoS, TArray<FTwinLinkMessage>& Out)
{
	FTwinLinkMessage& Message = Out.AddDefaulted_GetRef();
	Message.Topic = Topic;
	Message.QoS = QoS;
	const TSharedRef<TJsonWriter<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>> Writer = TJsonWriterFactory<TCHAR, TCondensedJsonPrintPolicy<TCHAR>>::Create(&Message.Payload);
	FJsonSerializer::Serialize(Body, Writer);
	++NextSeq;
	++Stats.Published;
}

void FTwinFleetLink::Ack(const FTwinFleetSim& Sim, const FString& OrderId, const FString& Reason, TArray<FTwinLinkMessage>& Out)
{
	TSharedRef<FJsonObject> Body = Header(Sim);
	Body->SetStringField(TEXT("order_id"), OrderId);
	Body->SetStringField(TEXT("result"), Reason.IsEmpty() ? TEXT("accepted") : TEXT("rejected"));
	if (!Reason.IsEmpty())
	{
		Body->SetStringField(TEXT("reason"), Reason);
	}
	Emit(Settings.Prefix + TEXT("/orders/") + OrderId + TEXT("/ack"), Body, 1, Out);
	Acks.Add(OrderId, Out.Last());
}

void FTwinFleetLink::Status(const FTwinFleetSim& Sim, const FTwinFleetEvent& Event, TArray<FTwinLinkMessage>& Out)
{
	// The order may have moved on since the event (collection runs once per tick): report the event's state.
	const FTwinOrder& Order = Sim.GetOrders()[Event.Order];
	const FString& OrderId = External.FindChecked(Event.Order);
	TSharedRef<FJsonObject> Body = Header(Sim);
	Body->SetStringField(TEXT("order_id"), OrderId);
	const bool bQueued = Event.Kind == ETwinFleetEventKind::OrderQueued;
	const bool bFinished = Event.Kind == ETwinFleetEventKind::OrderDone || Event.Kind == ETwinFleetEventKind::OrderFailed;
	Body->SetStringField(TEXT("status"), bQueued ? TEXT("queued") : Event.Kind == ETwinFleetEventKind::OrderAssigned ? TEXT("assigned")
		: Event.Kind == ETwinFleetEventKind::OrderDone ? TEXT("done") : TEXT("failed"));
	SetNullableString(Body, TEXT("robot"), !bQueued && Sim.GetRobots().IsValidIndex(Order.Robot) ? Sim.GetRobots()[Order.Robot].Name : FString());
	Body->SetNumberField(TEXT("created_s"), Round3(Order.CreatedTime));
	if (!bQueued && Order.AssignedTime >= 0.0)
	{
		Body->SetNumberField(TEXT("assigned_s"), Round3(Order.AssignedTime));
	}
	if (bFinished)
	{
		Body->SetNumberField(TEXT("done_s"), Round3(Order.DoneTime));
	}
	if (Event.Kind == ETwinFleetEventKind::OrderFailed)
	{
		Body->SetStringField(TEXT("reason"), Order.FailReason);
	}
	Emit(Settings.Prefix + TEXT("/orders/") + OrderId + TEXT("/status"), Body, 1, Out);
}

void FTwinFleetLink::HandleInbound(FTwinFleetSim& Sim, const FString& Topic, const FString& Payload, TArray<FTwinLinkMessage>& Out)
{
	auto FindRobotIdByName = [&Sim](const FString& Name) -> int32
	{
		for (const FTwinFleetRobot& R : Sim.GetRobots())
		{
			if (R.Name.Equals(Name, ESearchCase::IgnoreCase))
			{
				return R.Id;
			}
		}
		return INDEX_NONE;
	};
	auto EmitVdaState = [&](const FTwinFleetRobot& R)
	{
		TSharedRef<FJsonObject> Body = Header(Sim);
		Body->SetNumberField(TEXT("headerId"), static_cast<double>(NextSeq));
		Body->SetStringField(TEXT("timestamp"), FDateTime::UtcNow().ToIso8601());
		Body->SetStringField(TEXT("version"), TEXT("2.0.0"));
		Body->SetStringField(TEXT("manufacturer"), TEXT("TwinFleet"));
		Body->SetStringField(TEXT("serialNumber"), R.Name);
		Body->SetStringField(TEXT("orderId"), Sim.GetOrders().IsValidIndex(R.Order) ? Sim.GetOrders()[R.Order].Id : TEXT(""));
		Body->SetStringField(TEXT("lastNodeId"), NodeId(Sim, R.Node));
		Body->SetBoolField(TEXT("driving"), R.State.Speed > 0.02);
		Body->SetBoolField(TEXT("paused"), R.bPaused);
		Body->SetBoolField(TEXT("operatingMode"), !R.bFaulted);
		TSharedRef<FJsonObject> AgvPos = MakeShared<FJsonObject>();
		AgvPos->SetNumberField(TEXT("x"), Round3(R.State.X));
		AgvPos->SetNumberField(TEXT("y"), Round3(R.State.Y));
		AgvPos->SetNumberField(TEXT("theta"), Round3(R.State.Yaw));
		AgvPos->SetStringField(TEXT("mapId"), Sim.GetLayout().Id);
		Body->SetObjectField(TEXT("agvPosition"), AgvPos);
		TSharedRef<FJsonObject> Batt = MakeShared<FJsonObject>();
		Batt->SetNumberField(TEXT("batteryCharge"), Round3(R.BatterySoc * 100.0));
		Batt->SetBoolField(TEXT("charging"), R.Activity == ETwinRobotActivity::Charge);
		Body->SetObjectField(TEXT("batteryState"), Batt);
		Emit(TEXT("vda5050/v2/twinfleet/") + R.Name + TEXT("/state"), Body, 0, Out);
	};

	if (Topic == Settings.Prefix + TEXT("/robot/command"))
	{
		++Stats.Received;
		TSharedPtr<FJsonObject> Root;
		const TSharedRef<TJsonReader<TCHAR>> Reader = TJsonReaderFactory<TCHAR>::Create(Payload);
		FString RobotName;
		FString Cmd;
		if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid()
			|| !Root->TryGetStringField(TEXT("robot"), RobotName) || !Root->TryGetStringField(TEXT("command"), Cmd))
		{
			++Stats.Malformed;
			return;
		}
		const int32 RobotId = FindRobotIdByName(RobotName);
		bool bOk = false;
		FString Reason;
		if (RobotId == INDEX_NONE)
		{
			Reason = FString::Printf(TEXT("unknown robot '%s'"), *RobotName);
		}
		else if (Cmd == TEXT("pause")) { bOk = Sim.SetRobotPaused(RobotId, true); }
		else if (Cmd == TEXT("resume")) { bOk = Sim.SetRobotPaused(RobotId, false); }
		else if (Cmd == TEXT("charge")) { bOk = Sim.SendRobotToCharge(RobotId); if (!bOk) { Reason = TEXT("no free charger reachable"); } }
		else if (Cmd == TEXT("cancel")) { bOk = Sim.CancelRobotOrder(RobotId); if (!bOk) { Reason = TEXT("no active order"); } }
		else if (Cmd == TEXT("fault")) { bOk = Sim.SetRobotFault(RobotId, true); }
		else if (Cmd == TEXT("clear_fault")) { bOk = Sim.SetRobotFault(RobotId, false); }
		else { Reason = FString::Printf(TEXT("unknown command '%s'"), *Cmd); }

		TSharedRef<FJsonObject> AckBody = Header(Sim);
		FString ReqId;
		if (Root->TryGetStringField(TEXT("request_id"), ReqId))
		{
			AckBody->SetStringField(TEXT("request_id"), ReqId);
		}
		AckBody->SetStringField(TEXT("robot"), RobotName);
		AckBody->SetStringField(TEXT("command"), Cmd);
		AckBody->SetBoolField(TEXT("accepted"), bOk);
		AckBody->SetStringField(TEXT("reason"), Reason);
		Emit(Settings.Prefix + TEXT("/robot/command/ack"), AckBody, 1, Out);
		return;
	}

	if (Topic == Settings.Prefix + TEXT("/zone/control"))
	{
		++Stats.Received;
		TSharedPtr<FJsonObject> Root;
		const TSharedRef<TJsonReader<TCHAR>> Reader = TJsonReaderFactory<TCHAR>::Create(Payload);
		FString ZoneId;
		if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid() || !Root->TryGetStringField(TEXT("zone_id"), ZoneId))
		{
			++Stats.Malformed;
			return;
		}
		FString Kind = TEXT("maintenance");
		Root->TryGetStringField(TEXT("kind"), Kind);
		bool bActive = true;
		Root->TryGetBoolField(TEXT("active"), bActive);
		bool bOk = false;
		if (Kind == TEXT("obstacle")) { bOk = Sim.SetDynamicObstacleActive(ZoneId, bActive); }
		else if (Kind == TEXT("jit")) { bOk = Sim.SubmitUrgentCellJit(ZoneId); }
		else { bOk = Sim.SetMaintenanceZoneActive(ZoneId, bActive); }

		TSharedRef<FJsonObject> AckBody = Header(Sim);
		FString ReqId;
		if (Root->TryGetStringField(TEXT("request_id"), ReqId))
		{
			AckBody->SetStringField(TEXT("request_id"), ReqId);
		}
		AckBody->SetStringField(TEXT("zone_id"), ZoneId);
		AckBody->SetStringField(TEXT("kind"), Kind);
		AckBody->SetBoolField(TEXT("active"), bActive);
		AckBody->SetBoolField(TEXT("accepted"), bOk);
		Emit(Settings.Prefix + TEXT("/zone/control/ack"), AckBody, 1, Out);
		return;
	}

	if (Topic.StartsWith(TEXT("vda5050/v2/twinfleet/")) && Topic.EndsWith(TEXT("/instantActions")))
	{
		++Stats.Received;
		FString Serial = Topic.Mid(21);
		Serial.RemoveFromEnd(TEXT("/instantActions"));
		const int32 RobotId = FindRobotIdByName(Serial);
		if (RobotId == INDEX_NONE)
		{
			++Stats.Rejected;
			return;
		}
		TSharedPtr<FJsonObject> Root;
		const TSharedRef<TJsonReader<TCHAR>> Reader = TJsonReaderFactory<TCHAR>::Create(Payload);
		const TArray<TSharedPtr<FJsonValue>>* Actions = nullptr;
		if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid() || !Root->TryGetArrayField(TEXT("actions"), Actions))
		{
			++Stats.Malformed;
			return;
		}
		for (const TSharedPtr<FJsonValue>& Val : *Actions)
		{
			const TSharedPtr<FJsonObject>* ActObj = nullptr;
			FString ActionType;
			if (Val->TryGetObject(ActObj) && (*ActObj)->TryGetStringField(TEXT("actionType"), ActionType))
			{
				if (ActionType == TEXT("startPause")) { Sim.SetRobotPaused(RobotId, true); }
				else if (ActionType == TEXT("stopPause")) { Sim.SetRobotPaused(RobotId, false); }
				else if (ActionType == TEXT("cancelOrder")) { Sim.CancelRobotOrder(RobotId); }
				else if (ActionType == TEXT("startCharging")) { Sim.SendRobotToCharge(RobotId); }
				else if (ActionType == TEXT("clearFault")) { Sim.SetRobotFault(RobotId, false); }
			}
		}
		EmitVdaState(Sim.GetRobots()[RobotId]);
		return;
	}

	if (Topic.StartsWith(TEXT("vda5050/v2/twinfleet/")) && Topic.EndsWith(TEXT("/order")))
	{
		++Stats.Received;
		FString Serial = Topic.Mid(21);
		Serial.RemoveFromEnd(TEXT("/order"));
		const int32 RobotId = Serial.Equals(TEXT("all"), ESearchCase::IgnoreCase) ? INDEX_NONE : FindRobotIdByName(Serial);
		TSharedPtr<FJsonObject> Root;
		const TSharedRef<TJsonReader<TCHAR>> Reader = TJsonReaderFactory<TCHAR>::Create(Payload);
		FString VdaOrderId;
		const TArray<TSharedPtr<FJsonValue>>* Nodes = nullptr;
		if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid()
			|| !Root->TryGetStringField(TEXT("orderId"), VdaOrderId) || !Root->TryGetArrayField(TEXT("nodes"), Nodes) || Nodes->Num() == 0)
		{
			++Stats.Malformed;
			return;
		}
		TArray<int32> NodeIndices;
		for (const TSharedPtr<FJsonValue>& NVal : *Nodes)
		{
			const TSharedPtr<FJsonObject>* NObj = nullptr;
			FString Nid;
			if (NVal->TryGetObject(NObj) && (*NObj)->TryGetStringField(TEXT("nodeId"), Nid))
			{
				const int32 NodeIdx = Sim.GetLayout().FindNode(Nid);
				if (NodeIdx != INDEX_NONE)
				{
					NodeIndices.Add(NodeIdx);
				}
			}
		}
		if (NodeIndices.Num() >= 2)
		{
			TArray<FTwinTask> Tasks;
			FString Error;
			FTwinMacro::Transport().Expand({{TEXT("from"), NodeIndices[0]}, {TEXT("to"), NodeIndices.Last()}}, Tasks, Error);
			const int32 OrderIdx = Sim.GetOrders().Num();
			External.Add(OrderIdx, VdaOrderId);
			Sim.SubmitOrder(VdaOrderId, MoveTemp(Tasks), 1, TEXT("vda5050_transport"), RobotId);
			++Stats.Accepted;
		}
		else if (NodeIndices.Num() == 1)
		{
			TArray<FTwinTask> Tasks;
			FTwinTask& Move = Tasks.AddDefaulted_GetRef();
			Move.Kind = ETwinTaskKind::Move;
			Move.Node = NodeIndices[0];
			const int32 OrderIdx = Sim.GetOrders().Num();
			External.Add(OrderIdx, VdaOrderId);
			Sim.SubmitOrder(VdaOrderId, MoveTemp(Tasks), 1, TEXT("vda5050_move"), RobotId);
			++Stats.Accepted;
		}
		if (Sim.GetRobots().IsValidIndex(RobotId))
		{
			EmitVdaState(Sim.GetRobots()[RobotId]);
		}
		return;
	}

	if (Topic != Settings.Prefix + TEXT("/orders/submit"))
	{
		return;
	}
	++Stats.Received;
	TSharedPtr<FJsonObject> Root;
	const TSharedRef<TJsonReader<TCHAR>> Reader = TJsonReaderFactory<TCHAR>::Create(Payload);
	FString OrderId;
	if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid() || !Root->TryGetStringField(TEXT("order_id"), OrderId) || OrderId.IsEmpty())
	{
		++Stats.Malformed;
		UE_LOG(LogTwinFleet, Warning, TEXT("link: ignoring malformed order (not a JSON object with an order_id): %.200s"), *Payload);
		return;
	}
	if (const FTwinLinkMessage* Previous = Acks.Find(OrderId))
	{
		++Stats.Duplicates;
		Out.Add(*Previous);
		++Stats.Published;
		return;
	}

	// Validate everything before touching the sim, and report all problems at once.
	TArray<FString> Problems;
	if (OrderId.Len() > 64 || OrderId.Contains(TEXT("/")) || OrderId.Contains(TEXT("+")) || OrderId.Contains(TEXT("#")))
	{
		// The id becomes a topic level.
		Problems.Add(TEXT("order_id must be at most 64 characters without '/', '+' or '#'"));
	}
	double Version = 0.0;
	if (Root->TryGetNumberField(TEXT("schema_version"), Version) && static_cast<int32>(Version) != SchemaVersion)
	{
		Problems.Add(FString::Printf(TEXT("schema_version %d is not supported (expected %d)"), static_cast<int32>(Version), SchemaVersion));
	}
	const FTwinLayout& Layout = Sim.GetLayout();
	auto ReadNode = [&](const TCHAR* Key) -> int32
	{
		FString Name;
		if (!Root->TryGetStringField(Key, Name) || Name.IsEmpty())
		{
			Problems.Add(FString::Printf(TEXT("'%s' (node id) is required"), Key));
			return INDEX_NONE;
		}
		const int32 Node = Layout.FindNode(Name);
		if (Node == INDEX_NONE)
		{
			Problems.Add(FString::Printf(TEXT("unknown node '%s' in '%s'"), *Name, Key));
		}
		return Node;
	};
	FString Type = TEXT("transport");
	Root->TryGetStringField(TEXT("type"), Type);
	int32 From = INDEX_NONE;
	int32 To = INDEX_NONE;
	if (Type == TEXT("transport"))
	{
		From = ReadNode(TEXT("from"));
		To = ReadNode(TEXT("to"));
	}
	else if (Type == TEXT("move"))
	{
		To = ReadNode(TEXT("to"));
	}
	else
	{
		Problems.Add(FString::Printf(TEXT("unknown type '%s' (transport, move)"), *Type));
	}
	double PriorityValue = 0.0;
	if (Root->HasField(TEXT("priority")) && !Root->TryGetNumberField(TEXT("priority"), PriorityValue))
	{
		Problems.Add(TEXT("'priority' must be a number"));
	}
	int32 RobotId = INDEX_NONE;
	FString RobotName;
	if (Root->TryGetStringField(TEXT("robot"), RobotName) && !RobotName.IsEmpty())
	{
		for (const FTwinFleetRobot& Robot : Sim.GetRobots())
		{
			if (Robot.Name == RobotName)
			{
				RobotId = Robot.Id;
			}
		}
		if (RobotId == INDEX_NONE)
		{
			Problems.Add(FString::Printf(TEXT("unknown robot '%s'"), *RobotName));
		}
	}
	for (const FTwinOrder& Existing : Sim.GetOrders())
	{
		if (Existing.Id == OrderId)
		{
			Problems.Add(TEXT("order_id is already used by an internal order"));
			break;
		}
	}
	if (Problems.Num() > 0)
	{
		++Stats.Rejected;
		Ack(Sim, OrderId, FString::Join(Problems, TEXT("; ")), Out);
		return;
	}

	TArray<FTwinTask> Tasks;
	FString Macro = Type;
	if (Type == TEXT("transport"))
	{
		const FTwinMacro Transport = FTwinMacro::Transport();
		FString Error;
		Transport.Expand({{TEXT("from"), From}, {TEXT("to"), To}}, Tasks, Error);
		Macro = Transport.Name;
	}
	else
	{
		FTwinTask& Move = Tasks.AddDefaulted_GetRef();
		Move.Kind = ETwinTaskKind::Move;
		Move.Node = To;
	}
	++Stats.Accepted;
	// Register before the sim sees the order, so the "queued" event maps to the external id.
	const int32 OrderIndex = Sim.GetOrders().Num();
	External.Add(OrderIndex, OrderId);
	Ack(Sim, OrderId, FString(), Out);
	const int32 Submitted = Sim.SubmitOrder(OrderId, MoveTemp(Tasks), FMath::RoundToInt32(PriorityValue), Macro, RobotId);
	check(Submitted == OrderIndex);
}

void FTwinFleetLink::Collect(const FTwinFleetSim& Sim, TArray<FTwinLinkMessage>& Out)
{
	for (const FTwinFleetEvent& Event : Sim.GetEvents())
	{
		if (Event.Seq < NextEventSeq)
		{
			continue;
		}
		NextEventSeq = Event.Seq + 1;
		const bool bOrderEvent = Event.Kind == ETwinFleetEventKind::OrderQueued || Event.Kind == ETwinFleetEventKind::OrderAssigned
			|| Event.Kind == ETwinFleetEventKind::OrderDone || Event.Kind == ETwinFleetEventKind::OrderFailed;
		if (bOrderEvent && External.Contains(Event.Order))
		{
			Status(Sim, Event, Out);
		}
		const ETwinFleetSeverity Severity = SeverityOf(Event.Kind);
		auto EventBody = [&]()
		{
			TSharedRef<FJsonObject> Body = Header(Sim);
			Body->SetNumberField(TEXT("event_seq"), static_cast<double>(Event.Seq));
			Body->SetNumberField(TEXT("event_time"), Round3(Event.Time));
			Body->SetStringField(TEXT("kind"), LexToString(Event.Kind));
			Body->SetStringField(TEXT("severity"), LexToString(Severity));
			SetNullableString(Body, TEXT("robot"), Sim.GetRobots().IsValidIndex(Event.Robot) ? Sim.GetRobots()[Event.Robot].Name : FString());
			SetNullableString(Body, TEXT("order_id"), Sim.GetOrders().IsValidIndex(Event.Order) ? Sim.GetOrders()[Event.Order].Id : FString());
			Body->SetStringField(TEXT("text"), Event.Text);
			return Body;
		};
		if (Settings.bPublishEvents)
		{
			Emit(Settings.Prefix + TEXT("/fleet/events"), EventBody(), 1, Out);
		}
		if (Severity != ETwinFleetSeverity::Info)
		{
			Emit(Settings.Prefix + TEXT("/alarms"), EventBody(), 1, Out);
		}
	}

	const double Now = Sim.GetSimTime();
	if (Settings.StateHz > 0.0 && Now + 1e-9 >= NextStateTime)
	{
		NextStateTime = (FMath::FloorToDouble(Now * Settings.StateHz + 1e-6) + 1.0) / Settings.StateHz;
		TSharedRef<FJsonObject> Body = Header(Sim);
		Body->SetStringField(TEXT("layout"), Sim.GetLayout().Id);
		Body->SetNumberField(TEXT("queued"), Sim.NumQueued());
		TArray<TSharedPtr<FJsonValue>> Robots;
		double SocSum = 0.0;
		for (const FTwinFleetRobot& Robot : Sim.GetRobots())
		{
			const FTwinRobotSpec& Spec = Sim.GetRobotSpec(Robot.Id);
			SocSum += Robot.BatterySoc;
			TSharedRef<FJsonObject> Entry = MakeShared<FJsonObject>();
			Entry->SetNumberField(TEXT("id"), Robot.Id);
			Entry->SetStringField(TEXT("name"), Robot.Name);
			Entry->SetStringField(TEXT("spec"), Spec.Id);
			Entry->SetStringField(TEXT("capability"), Spec.Capability);
			Entry->SetNumberField(TEXT("x"), Round3(Robot.State.X));
			Entry->SetNumberField(TEXT("y"), Round3(Robot.State.Y));
			Entry->SetNumberField(TEXT("yaw"), Round3(Robot.State.Yaw));
			Entry->SetNumberField(TEXT("speed"), Round3(Robot.State.Speed));
			Entry->SetNumberField(TEXT("soc"), Round3(Robot.BatterySoc));
			Entry->SetBoolField(TEXT("carrying"), Robot.bCarryingPayload);
			Entry->SetStringField(TEXT("mode"), RobotMode(Sim, Robot));
			SetNullableString(Entry, TEXT("node"), NodeId(Sim, Robot.Node));
			SetNullableString(Entry, TEXT("goal"), NodeId(Sim, Robot.DetourNode != INDEX_NONE ? Robot.DetourNode : Robot.GoalNode));
			SetNullableString(Entry, TEXT("order_id"), Sim.GetOrders().IsValidIndex(Robot.Order) ? Sim.GetOrders()[Robot.Order].Id : FString());
			Robots.Add(MakeShared<FJsonValueObject>(Entry));
		}
		Body->SetArrayField(TEXT("robots"), Robots);
		Emit(Settings.Prefix + TEXT("/fleet/state"), Body, 0, Out);
	}
	if (Settings.KpiHz > 0.0 && Now + 1e-9 >= NextKpiTime)
	{
		NextKpiTime = (FMath::FloorToDouble(Now * Settings.KpiHz + 1e-6) + 1.0) / Settings.KpiHz;
		const FTwinFleetKpi& Kpi = Sim.GetKpi();
		const double Hours = Kpi.MeasuredSeconds / 3600.0;
		const int32 NumRobots = Sim.GetRobots().Num();
		const double RobotSeconds = Kpi.MeasuredSeconds * NumRobots;
		double SocSum = 0.0;
		for (const FTwinFleetRobot& R : Sim.GetRobots())
		{
			SocSum += R.BatterySoc;
		}
		TSharedRef<FJsonObject> Body = Header(Sim);
		Body->SetNumberField(TEXT("measured_s"), Round3(Kpi.MeasuredSeconds));
		Body->SetNumberField(TEXT("orders_done"), Kpi.OrdersDone);
		Body->SetNumberField(TEXT("orders_failed"), Kpi.OrdersFailed);
		Body->SetNumberField(TEXT("queued"), Sim.NumQueued());
		Body->SetNumberField(TEXT("throughput_per_hour"), Hours > 0.0 ? Round3(Kpi.OrdersDone / Hours) : 0.0);
		Body->SetNumberField(TEXT("utilization"), RobotSeconds > 0.0 ? Round3(Kpi.BusySeconds / RobotSeconds) : 0.0);
		Body->SetNumberField(TEXT("traffic_wait_share"), RobotSeconds > 0.0 ? Round3(Kpi.TrafficWaitSeconds / RobotSeconds) : 0.0);
		Body->SetNumberField(TEXT("protective_stops"), Kpi.ProtectiveStops);
		Body->SetNumberField(TEXT("interventions"), Kpi.Interventions);
		Body->SetNumberField(TEXT("deadlocks"), Kpi.Deadlocks);
		Body->SetNumberField(TEXT("collisions"), Kpi.Collisions);
		Body->SetNumberField(TEXT("charging_s"), Round3(Kpi.ChargingSeconds));
		Body->SetNumberField(TEXT("starvation_s"), Round3(Kpi.LineStarvationSeconds));
		Body->SetNumberField(TEXT("mean_soc"), NumRobots > 0 ? Round3(SocSum / NumRobots) : 1.0);
		Emit(Settings.Prefix + TEXT("/fleet/kpi"), Body, 0, Out);
	}
	if (Settings.bPublishScans && Settings.ScanHz > 0.0 && Now + 1e-9 >= NextScanTime)
	{
		NextScanTime = (FMath::FloorToDouble(Now * Settings.ScanHz + 1e-6) + 1.0) / Settings.ScanHz;
		const FTwinScan2DParams& Scanner = Sim.GetRobotSpec().Safety.Scanner;
		TSharedRef<FJsonObject> Body = Header(Sim);
		TArray<TSharedPtr<FJsonValue>> Scans;
		for (const FTwinFleetRobot& Robot : Sim.GetRobots())
		{
			const FTwinLaserScan& Scan = Robot.Safety.LastScan;
			if (Scan.Ranges.Num() == 0)
			{
				continue;
			}
			TSharedRef<FJsonObject> Entry = MakeShared<FJsonObject>();
			Entry->SetNumberField(TEXT("id"), Robot.Id);
			Entry->SetStringField(TEXT("robot"), Robot.Name);
			Entry->SetStringField(TEXT("frame_id"), FString::Printf(TEXT("amr_%d/laser_link"), Robot.Id));
			TArray<TSharedPtr<FJsonValue>> Mount;
			Mount.Add(MakeShared<FJsonValueNumber>(Round3(Scanner.MountPosition.X)));
			Mount.Add(MakeShared<FJsonValueNumber>(Round3(Scanner.MountPosition.Y)));
			Mount.Add(MakeShared<FJsonValueNumber>(Round3(FMath::DegreesToRadians(Scanner.MountYawDeg))));
			Entry->SetArrayField(TEXT("mount"), Mount);
			Entry->SetNumberField(TEXT("angle_min"), Scan.AngleMin);
			Entry->SetNumberField(TEXT("angle_max"), Scan.AngleMax);
			Entry->SetNumberField(TEXT("angle_increment"), Scan.AngleIncrement);
			Entry->SetNumberField(TEXT("range_min"), Scan.RangeMin);
			Entry->SetNumberField(TEXT("range_max"), Scan.RangeMax);
			TArray<TSharedPtr<FJsonValue>> Ranges;
			Ranges.Reserve(Scan.Ranges.Num());
			for (const float R : Scan.Ranges)
			{
				if (FMath::IsFinite(R))
				{
					Ranges.Add(MakeShared<FJsonValueNumber>(Round3(R)));
				}
				else
				{
					Ranges.Add(MakeShared<FJsonValueNull>());
				}
			}
			Entry->SetArrayField(TEXT("ranges"), Ranges);
			Scans.Add(MakeShared<FJsonValueObject>(Entry));
		}
		if (Scans.Num() > 0)
		{
			Body->SetArrayField(TEXT("scans"), Scans);
			Emit(Settings.Prefix + TEXT("/fleet/scans"), Body, 0, Out);
		}
	}
}
