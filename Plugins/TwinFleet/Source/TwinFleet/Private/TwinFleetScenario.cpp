#include "TwinFleetScenario.h"

#include "Misc/FileHelper.h"
#include "Misc/Parse.h"
#include "TwinJson.h"

namespace
{
	bool ParseTaskKind(const FString& Text, ETwinTaskKind& Out)
	{
		for (const ETwinTaskKind Kind : {ETwinTaskKind::Move, ETwinTaskKind::Pickup, ETwinTaskKind::Drop, ETwinTaskKind::Wait})
		{
			if (Text == LexToString(Kind))
			{
				Out = Kind;
				return true;
			}
		}
		return false;
	}

	FString LayoutArgToPath(const FString& Arg)
	{
		return Arg.EndsWith(TEXT(".json")) ? Arg : FString::Printf(TEXT("layouts/%s.json"), *Arg);
	}
}

bool FTwinScenario::Parse(const FString& Text, const FString& SourceName, FTwinScenario& Out, FString& OutErrors)
{
	FTwinJsonReader R(SourceName);
	const TSharedPtr<FJsonObject> Root = R.ParseString(Text);
	if (!Root.IsValid())
	{
		OutErrors = R.ErrorSummary();
		return false;
	}
	FTwinScenario S;
	S.SourcePath = SourceName;
	R.Header(Root, TEXT("amrtwin-scenario"), 1);
	S.Id = R.String(Root, TEXT("id"), TEXT("$"));
	S.Description = R.String(Root, TEXT("description"), TEXT("$"), FString());
	S.LayoutPath = R.String(Root, TEXT("layout"), TEXT("$"), S.LayoutPath);
	S.RobotPath = R.String(Root, TEXT("robot"), TEXT("$"), S.RobotPath);
	if (R.Has(Root, TEXT("fleet")))
	{
		int32 Total = 0;
		const TArray<TSharedPtr<FJsonValue>> FleetArr = R.Array(Root, TEXT("fleet"), TEXT("$"));
		for (int32 Index = 0; Index < FleetArr.Num(); ++Index)
		{
			const FString Where = FString::Printf(TEXT("$.fleet[%d]"), Index);
			const TSharedPtr<FJsonObject> Obj = R.AsObject(FleetArr[Index], Where);
			FTwinScenario::FFleetGroup Group;
			Group.RobotPath = R.String(Obj, TEXT("robot"), Where);
			Group.Count = FMath::Max(static_cast<int32>(R.Number(Obj, TEXT("count"), Where, 1.0)), 1);
			Total += Group.Count;
			S.FleetGroups.Add(MoveTemp(Group));
		}
		S.NumRobots = R.Has(Root, TEXT("robots")) ? R.Integer(Root, TEXT("robots"), TEXT("$")) : Total;
	}
	else
	{
		S.NumRobots = R.Integer(Root, TEXT("robots"), TEXT("$"));
	}
	if (S.NumRobots < 1)
	{
		R.Error(TEXT("$.robots"), TEXT("must be >= 1"));
	}
	for (const TSharedPtr<FJsonValue>& Value : R.Array(Root, TEXT("start_nodes"), TEXT("$"), false))
	{
		FString NodeId;
		if (Value.IsValid() && Value->TryGetString(NodeId))
		{
			S.StartNodes.Add(NodeId);
		}
		else
		{
			R.Error(TEXT("$.start_nodes"), TEXT("expected node id strings"));
		}
	}
	S.DurationSeconds = R.Positive(Root, TEXT("duration_s"), TEXT("$"), S.DurationSeconds);
	S.Config.WarmupSeconds = R.Number(Root, TEXT("warmup_s"), TEXT("$"), 0.0);
	S.Config.Seed = static_cast<int32>(R.Number(Root, TEXT("seed"), TEXT("$"), 1.0));
	if (R.Has(Root, TEXT("nav_mode")))
	{
		const FString ModeText = R.String(Root, TEXT("nav_mode"), TEXT("$"), TEXT("rail"));
		if (!ParseNavMode(ModeText, S.Config.NavMode))
		{
			R.Error(TEXT("$.nav_mode"), FString::Printf(TEXT("'%s' is not rail | amr"), *ModeText));
		}
	}
	if (R.Has(Root, TEXT("charge_policy")))
	{
		const FString ChargeText = R.String(Root, TEXT("charge_policy"), TEXT("$"), TEXT("off"));
		if (!ParseChargePolicy(ChargeText, S.Config.ChargePolicy))
		{
			R.Error(TEXT("$.charge_policy"), FString::Printf(TEXT("'%s' is not off | critical | opportunity"), *ChargeText));
		}
	}
	S.Config.BatteryDrainScale = R.Positive(Root, TEXT("battery_drain_scale"), TEXT("$"), S.Config.BatteryDrainScale);
	if (R.Has(Root, TEXT("dispatch_policy")))
	{
		const FString DispText = R.String(Root, TEXT("dispatch_policy"), TEXT("$"), TEXT("greedy"));
		if (!ParseDispatchPolicy(DispText, S.Config.DispatchPolicy))
		{
			R.Error(TEXT("$.dispatch_policy"), FString::Printf(TEXT("'%s' is not greedy | smart"), *DispText));
		}
	}

	if (R.Has(Root, TEXT("traffic")))
	{
		const TSharedPtr<FJsonObject> Traffic = R.Object(Root, TEXT("traffic"), TEXT("$"));
		S.Config.Traffic.bEnabled = R.Bool(Traffic, TEXT("enabled"), TEXT("$.traffic"), true);
		S.Config.Traffic.LookaheadNodes = static_cast<int32>(R.Number(Traffic, TEXT("lookahead_nodes"), TEXT("$.traffic"), S.Config.Traffic.LookaheadNodes));
		S.Config.Traffic.StallSeconds = R.Positive(Traffic, TEXT("stall_s"), TEXT("$.traffic"), S.Config.Traffic.StallSeconds);
	}
	if (R.Has(Root, TEXT("safety")))
	{
		const TSharedPtr<FJsonObject> Safety = R.Object(Root, TEXT("safety"), TEXT("$"));
		const FString Mode = R.String(Safety, TEXT("mode"), TEXT("$.safety"), LexToString(S.Config.SafetyMode));
		if (!ParseSafetyMode(Mode, S.Config.SafetyMode))
		{
			R.Error(TEXT("$.safety.mode"), FString::Printf(TEXT("'%s' is not off | speed_linked | fixed_large"), *Mode));
		}
		S.Config.InterventionSeconds = R.Positive(Safety, TEXT("intervention_s"), TEXT("$.safety"), S.Config.InterventionSeconds);
		S.Config.InterventionPenaltySeconds = R.Number(Safety, TEXT("intervention_penalty_s"), TEXT("$.safety"), S.Config.InterventionPenaltySeconds);
	}
	if (R.Has(Root, TEXT("workers")))
	{
		const TSharedPtr<FJsonObject> Workers = R.Object(Root, TEXT("workers"), TEXT("$"));
		S.Config.Workers.Count = static_cast<int32>(R.Number(Workers, TEXT("count"), TEXT("$.workers"), 0.0));
		S.Config.Workers.Radius = R.Positive(Workers, TEXT("radius"), TEXT("$.workers"), S.Config.Workers.Radius);
		S.Config.Workers.PauseJitter = R.Number(Workers, TEXT("pause_jitter"), TEXT("$.workers"), S.Config.Workers.PauseJitter);
		S.Config.Workers.TurnAroundSeconds = R.Positive(Workers, TEXT("turn_around_s"), TEXT("$.workers"), S.Config.Workers.TurnAroundSeconds);
		if (S.Config.Workers.Count < 0)
		{
			R.Error(TEXT("$.workers.count"), TEXT("must be >= 0"));
		}
	}
	if (R.Has(Root, TEXT("demand")))
	{
		const TSharedPtr<FJsonObject> Demand = R.Object(Root, TEXT("demand"), TEXT("$"));
		const FString Mode = R.String(Demand, TEXT("mode"), TEXT("$.demand"), TEXT("saturate"));
		if (Mode != TEXT("saturate") && Mode != TEXT("none") && Mode != TEXT("factory_jit"))
		{
			R.Error(TEXT("$.demand.mode"), FString::Printf(TEXT("'%s' is not saturate | none | factory_jit"), *Mode));
		}
		S.bSaturate = Mode == TEXT("saturate") || Mode == TEXT("factory_jit");
		S.Config.bFactoryJitDemand = Mode == TEXT("factory_jit");
		S.QueueLength = static_cast<int32>(R.Number(Demand, TEXT("queue"), TEXT("$.demand"), 0.0));
		S.Config.PickSeconds = R.Number(Demand, TEXT("pick_s"), TEXT("$.demand"), S.Config.PickSeconds);
		S.Config.DropSeconds = R.Number(Demand, TEXT("drop_s"), TEXT("$.demand"), S.Config.DropSeconds);
	}

	const TArray<TSharedPtr<FJsonValue>> Orders = R.Array(Root, TEXT("orders"), TEXT("$"), false);
	for (int32 Index = 0; Index < Orders.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.orders[%d]"), Index);
		const TSharedPtr<FJsonObject> Object = R.AsObject(Orders[Index], Where);
		if (!Object.IsValid())
		{
			continue;
		}
		FTwinScenarioOrder& Order = S.Orders.AddDefaulted_GetRef();
		Order.Id = R.String(Object, TEXT("id"), Where, FString::Printf(TEXT("s%03d"), Index + 1));
		Order.AtSeconds = R.Number(Object, TEXT("at_s"), Where, 0.0);
		Order.Priority = static_cast<int32>(R.Number(Object, TEXT("priority"), Where, 0.0));
		Order.Robot = static_cast<int32>(R.Number(Object, TEXT("robot"), Where, -1.0));
		Order.Capability = R.String(Object, TEXT("capability"), Where, TEXT(""));
		if (R.Has(Object, TEXT("macro")))
		{
			Order.Macro = R.String(Object, TEXT("macro"), Where);
			if (Order.Macro != TEXT("transport"))
			{
				R.Error(FTwinJsonReader::Join(Where, TEXT("macro")), FString::Printf(TEXT("unknown macro '%s'"), *Order.Macro));
			}
			Order.Slots.Add(TEXT("from"), R.String(Object, TEXT("from"), Where));
			Order.Slots.Add(TEXT("to"), R.String(Object, TEXT("to"), Where));
			continue;
		}
		const TArray<TSharedPtr<FJsonValue>> Tasks = R.Array(Object, TEXT("tasks"), Where);
		for (int32 TaskIndex = 0; TaskIndex < Tasks.Num(); ++TaskIndex)
		{
			const FString TaskWhere = FString::Printf(TEXT("%s.tasks[%d]"), *Where, TaskIndex);
			const TSharedPtr<FJsonObject> TaskObject = R.AsObject(Tasks[TaskIndex], TaskWhere);
			if (!TaskObject.IsValid())
			{
				continue;
			}
			FTwinScenarioOrder::FTask& Task = Order.Tasks.AddDefaulted_GetRef();
			const FString Kind = R.String(TaskObject, TEXT("kind"), TaskWhere);
			if (!ParseTaskKind(Kind, Task.Kind))
			{
				R.Error(FTwinJsonReader::Join(TaskWhere, TEXT("kind")), FString::Printf(TEXT("'%s' is not move | pickup | drop | wait"), *Kind));
			}
			Task.Seconds = R.Number(TaskObject, TEXT("s"), TaskWhere, 0.0);
			if (Task.Kind != ETwinTaskKind::Wait)
			{
				Task.Node = R.String(TaskObject, TEXT("node"), TaskWhere);
			}
		}
		if (Order.Tasks.Num() == 0)
		{
			R.Error(Where, TEXT("needs a macro or at least one task"));
		}
	}
	if (R.HasErrors())
	{
		OutErrors = R.ErrorSummary();
		return false;
	}
	S.Config.ScenarioId = S.Id;
	Out = MoveTemp(S);
	return true;
}

bool FTwinScenario::LoadFile(const FString& Path, FTwinScenario& Out, FString& OutErrors)
{
	FString Text;
	const FString Resolved = TwinPaths::ResolveProjectPath(Path);
	if (!FFileHelper::LoadFileToString(Text, *Resolved))
	{
		OutErrors = FString::Printf(TEXT("%s: cannot read file"), *Resolved);
		return false;
	}
	return Parse(Text, Resolved, Out, OutErrors);
}

bool FTwinScenario::ApplyCommandLine(const TCHAR* CommandLine, const TCHAR* Prefix, FString& OutError)
{
	auto Key = [Prefix](const TCHAR* Name) { return FString(Prefix) + Name + TEXT("="); };
	FString Text;
	if (FParse::Value(CommandLine, *Key(TEXT("Layout")), Text))
	{
		LayoutPath = LayoutArgToPath(Text);
	}
	FParse::Value(CommandLine, *Key(TEXT("Robot")), RobotPath);
	if (FParse::Value(CommandLine, *Key(TEXT("Robots")), NumRobots))
	{
		StartNodes.Reset(); // explicit start nodes belong to the original robot count
	}
	if (FParse::Value(CommandLine, *Key(TEXT("Traffic")), Text))
	{
		if (Text != TEXT("on") && Text != TEXT("off"))
		{
			OutError = FString::Printf(TEXT("Traffic=%s: expected on | off"), *Text);
			return false;
		}
		Config.Traffic.bEnabled = Text == TEXT("on");
	}
	if (FParse::Value(CommandLine, *Key(TEXT("Safety")), Text) && !ParseSafetyMode(Text, Config.SafetyMode))
	{
		OutError = FString::Printf(TEXT("Safety=%s: expected off | speed_linked | fixed_large"), *Text);
		return false;
	}
	if (FParse::Value(CommandLine, *Key(TEXT("Nav")), Text) && !ParseNavMode(Text, Config.NavMode))
	{
		OutError = FString::Printf(TEXT("Nav=%s: expected rail | amr"), *Text);
		return false;
	}
	if (FParse::Value(CommandLine, *Key(TEXT("Charge")), Text) && !ParseChargePolicy(Text, Config.ChargePolicy))
	{
		OutError = FString::Printf(TEXT("Charge=%s: expected off | critical | opportunity"), *Text);
		return false;
	}
	if (FParse::Value(CommandLine, *Key(TEXT("Dispatch")), Text) && !ParseDispatchPolicy(Text, Config.DispatchPolicy))
	{
		OutError = FString::Printf(TEXT("Dispatch=%s: expected greedy | smart"), *Text);
		return false;
	}
	FParse::Value(CommandLine, *Key(TEXT("Seed")), Config.Seed);
	FParse::Value(CommandLine, *Key(TEXT("Seconds")), DurationSeconds);
	FParse::Value(CommandLine, *Key(TEXT("Warmup")), Config.WarmupSeconds);
	FParse::Value(CommandLine, *Key(TEXT("Queue")), QueueLength);
	FParse::Value(CommandLine, *Key(TEXT("Lookahead")), Config.Traffic.LookaheadNodes);
	FParse::Value(CommandLine, *Key(TEXT("Pick")), Config.PickSeconds);
	FParse::Value(CommandLine, *Key(TEXT("Workers")), Config.Workers.Count);
	if (NumRobots < 1 || DurationSeconds <= 0.0)
	{
		OutError = TEXT("Robots must be >= 1 and Seconds > 0");
		return false;
	}
	return true;
}

bool FTwinScenario::Instantiate(FTwinFleetSim& Sim, FString& OutError) const
{
	FTwinFleetConfig RunConfig = Config;
	RunConfig.ScenarioId = Id;
	RunConfig.SaturateQueue = bSaturate ? (QueueLength > 0 ? QueueLength : NumRobots) : 0;
	TArray<FString> SpecPaths;
	TArray<int32> PerRobotSpecIndex;
	if (FleetGroups.Num() > 0)
	{
		for (int32 G = 0; G < FleetGroups.Num(); ++G)
		{
			SpecPaths.Add(FleetGroups[G].RobotPath);
			for (int32 K = 0; K < FleetGroups[G].Count && PerRobotSpecIndex.Num() < NumRobots; ++K)
			{
				PerRobotSpecIndex.Add(G);
			}
		}
		while (PerRobotSpecIndex.Num() < NumRobots)
		{
			PerRobotSpecIndex.Add(0);
		}
	}
	else
	{
		SpecPaths.Add(RobotPath);
		PerRobotSpecIndex.Init(0, NumRobots);
	}
	if (!Sim.Setup(LayoutPath, SpecPaths, RunConfig, OutError))
	{
		return false;
	}
	const FTwinLayout& Layout = Sim.GetLayout();
	TArray<int32> Starts;
	if (StartNodes.Num() > 0)
	{
		for (const FString& NodeId : StartNodes)
		{
			const int32 Node = Layout.FindNode(NodeId);
			if (Node == INDEX_NONE)
			{
				OutError = FString::Printf(TEXT("%s: unknown start node '%s'"), *Id, *NodeId);
				return false;
			}
			Starts.Add(Node);
		}
	}
	else
	{
		Starts = Sim.StartNodes(NumRobots);
	}
	if (Starts.Num() < NumRobots)
	{
		OutError = FString::Printf(TEXT("%s: only %d start nodes for %d robots"), *Id, Starts.Num(), NumRobots);
		return false;
	}
	for (int32 Index = 0; Index < NumRobots; ++Index)
	{
		if (Sim.AddRobot(Starts[Index], PerRobotSpecIndex[Index]) == INDEX_NONE)
		{
			OutError = FString::Printf(TEXT("%s: start node %s is taken"), *Id, *Layout.Nodes[Starts[Index]].Id);
			return false;
		}
	}
	for (const FTwinScenarioOrder& Order : Orders)
	{
		TArray<FTwinTask> Tasks;
		if (!Order.Macro.IsEmpty())
		{
			TMap<FString, int32> Slots;
			for (const TPair<FString, FString>& Slot : Order.Slots)
			{
				Slots.Add(Slot.Key, Layout.FindNode(Slot.Value));
			}
			if (!FTwinMacro::Transport().Expand(Slots, Tasks, OutError))
			{
				OutError = FString::Printf(TEXT("%s: order %s: %s (unknown node?)"), *Id, *Order.Id, *OutError);
				return false;
			}
		}
		else
		{
			for (const FTwinScenarioOrder::FTask& Task : Order.Tasks)
			{
				FTwinTask& Resolved = Tasks.AddDefaulted_GetRef();
				Resolved.Kind = Task.Kind;
				Resolved.Seconds = Task.Seconds;
				if (Task.Kind != ETwinTaskKind::Wait)
				{
					Resolved.Node = Layout.FindNode(Task.Node);
					if (Resolved.Node == INDEX_NONE)
					{
						OutError = FString::Printf(TEXT("%s: order %s: unknown node '%s'"), *Id, *Order.Id, *Task.Node);
						return false;
					}
				}
			}
		}
		if (Order.Robot >= NumRobots)
		{
			OutError = FString::Printf(TEXT("%s: order %s: robot %d does not exist"), *Id, *Order.Id, Order.Robot);
			return false;
		}
		Sim.ScheduleOrder(Order.AtSeconds, Order.Id, MoveTemp(Tasks), Order.Priority, Order.Macro, Order.Robot >= 0 ? Order.Robot : INDEX_NONE, Order.Capability);
	}
	return true;
}
