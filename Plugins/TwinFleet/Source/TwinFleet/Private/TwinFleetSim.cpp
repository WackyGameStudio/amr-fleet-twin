#include "TwinFleetSim.h"

#include "Algo/StableSort.h"
#include "Dom/JsonObject.h"
#include "Policies/PrettyJsonPrintPolicy.h"
#include "ProfilingDebugging/CpuProfilerTrace.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "TwinFleetModule.h"
#include "TwinJson.h"

namespace
{
	constexpr int32 HashEverySteps = 50;
	/** A robot that gave way this recently is not asked to replan again (it evacuates) and is chosen last (s). */
	constexpr double RepeatVictimSeconds = 20.0;

	struct FBox2DOriented
	{
		FVector2D Center;
		FVector2D Axis[2];
		double Half[2];
	};

	FBox2DOriented Footprint(const FTwinDiffDriveState& State, double Length, double Width)
	{
		FBox2DOriented Box;
		Box.Center = FVector2D(State.X, State.Y);
		Box.Axis[0] = FVector2D(FMath::Cos(State.Yaw), FMath::Sin(State.Yaw));
		Box.Axis[1] = FVector2D(-Box.Axis[0].Y, Box.Axis[0].X);
		Box.Half[0] = 0.5 * Length;
		Box.Half[1] = 0.5 * Width;
		return Box;
	}

	/** Separating axis test for two oriented rectangles. */
	bool Overlaps(const FBox2DOriented& A, const FBox2DOriented& B)
	{
		const FVector2D Delta = B.Center - A.Center;
		for (const FBox2DOriented* Box : {&A, &B})
		{
			for (int32 AxisIndex = 0; AxisIndex < 2; ++AxisIndex)
			{
				const FVector2D Axis = Box->Axis[AxisIndex];
				const double RA = A.Half[0] * FMath::Abs(FVector2D::DotProduct(A.Axis[0], Axis)) + A.Half[1] * FMath::Abs(FVector2D::DotProduct(A.Axis[1], Axis));
				const double RB = B.Half[0] * FMath::Abs(FVector2D::DotProduct(B.Axis[0], Axis)) + B.Half[1] * FMath::Abs(FVector2D::DotProduct(B.Axis[1], Axis));
				if (FMath::Abs(FVector2D::DotProduct(Delta, Axis)) > RA + RB)
				{
					return false;
				}
			}
		}
		return true;
	}

	void HashInt(uint64& Hash, int64 Value)
	{
		for (int32 Byte = 0; Byte < 8; ++Byte)
		{
			Hash ^= static_cast<uint64>((Value >> (Byte * 8)) & 0xff);
			Hash *= 1099511628211ull;
		}
	}

	double PointSegmentDistSq(const FVector2D& P, const FVector2D& A, const FVector2D& B)
	{
		const FVector2D AB = B - A;
		const double LenSq = AB.SizeSquared();
		if (LenSq < 1e-9)
		{
			return FVector2D::DistSquared(P, A);
		}
		const double T = FMath::Clamp(FVector2D::DotProduct(P - A, AB) / LenSq, 0.0, 1.0);
		return FVector2D::DistSquared(P, A + AB * T);
	}
}

const TCHAR* LexToString(ETwinNavMode Mode)
{
	return Mode == ETwinNavMode::HybridAmr ? TEXT("amr") : TEXT("rail");
}

bool ParseNavMode(const FString& Text, ETwinNavMode& Out)
{
	if (Text == TEXT("rail") || Text == TEXT("agv"))
	{
		Out = ETwinNavMode::Rail;
		return true;
	}
	if (Text == TEXT("amr") || Text == TEXT("hybrid"))
	{
		Out = ETwinNavMode::HybridAmr;
		return true;
	}
	return false;
}

const TCHAR* LexToString(ETwinChargePolicy Policy)
{
	switch (Policy)
	{
	case ETwinChargePolicy::CriticalOnly: return TEXT("critical");
	case ETwinChargePolicy::Opportunity: return TEXT("opportunity");
	default: return TEXT("off");
	}
}

bool ParseChargePolicy(const FString& Text, ETwinChargePolicy& Out)
{
	if (Text == TEXT("off") || Text == TEXT("none"))
	{
		Out = ETwinChargePolicy::Off;
		return true;
	}
	if (Text == TEXT("critical") || Text == TEXT("critical_only"))
	{
		Out = ETwinChargePolicy::CriticalOnly;
		return true;
	}
	if (Text == TEXT("opportunity") || Text == TEXT("smart"))
	{
		Out = ETwinChargePolicy::Opportunity;
		return true;
	}
	return false;
}

const TCHAR* LexToString(ETwinDispatchPolicy Policy)
{
	return Policy == ETwinDispatchPolicy::SmartFms ? TEXT("smart") : TEXT("greedy");
}

bool ParseDispatchPolicy(const FString& Text, ETwinDispatchPolicy& Out)
{
	if (Text == TEXT("greedy") || Text == TEXT("fifo"))
	{
		Out = ETwinDispatchPolicy::Greedy;
		return true;
	}
	if (Text == TEXT("smart") || Text == TEXT("smart_fms") || Text == TEXT("acs"))
	{
		Out = ETwinDispatchPolicy::SmartFms;
		return true;
	}
	return false;
}

bool FTwinFleetSim::Setup(const FString& LayoutPath, const FString& RobotSpecPath, const FTwinFleetConfig& InConfig, FString& OutError)
{
	return Setup(LayoutPath, TArray<FString>{RobotSpecPath}, InConfig, OutError);
}

bool FTwinFleetSim::Setup(const FString& LayoutPath, const TArray<FString>& RobotSpecPaths, const FTwinFleetConfig& InConfig, FString& OutError)
{
	bReady = false;
	FTwinLayout NewLayout;
	if (!FTwinLayout::LoadFile(TwinPaths::ResolveProjectPath(LayoutPath), NewLayout, OutError))
	{
		return false;
	}
	if (RobotSpecPaths.Num() == 0)
	{
		OutError = TEXT("at least one robot spec path is required");
		return false;
	}
	TArray<FTwinRobotSpec> NewSpecs;
	for (const FString& Path : RobotSpecPaths)
	{
		FTwinRobotSpec Spec;
		if (!FTwinRobotSpec::LoadFile(TwinPaths::ResolveProjectPath(Path), Spec, OutError))
		{
			return false;
		}
		NewSpecs.Add(MoveTemp(Spec));
	}
	Setup(NewLayout, NewSpecs, InConfig);
	return true;
}

void FTwinFleetSim::Setup(const FTwinLayout& InLayout, const FTwinRobotSpec& InSpec, const FTwinFleetConfig& InConfig)
{
	Setup(InLayout, TArray<FTwinRobotSpec>{InSpec}, InConfig);
}

void FTwinFleetSim::Setup(const FTwinLayout& InLayout, const TArray<FTwinRobotSpec>& InSpecs, const FTwinFleetConfig& InConfig)
{
	Layout = InLayout;
	RobotSpecs = InSpecs.Num() > 0 ? InSpecs : TArray<FTwinRobotSpec>{FTwinRobotSpec()};
	RobotSpec = RobotSpecs[0];
	Config = InConfig;

	FTwinGraphSettings GraphSettings;
	GraphSettings.NominalSpeed = RobotSpec.Dynamics.MaxSpeed;
	GraphSettings.TurnSecondsPerRad = 1.0 / RobotSpec.Dynamics.MaxYawRate();
	Graph.Build(Layout, GraphSettings);
	StepSeconds = 1.0 / FMath::Max(RobotSpec.Dynamics.StepHz, 1.0);

	// Two robots on nodes this far apart cannot touch, whatever their headings (circumscribed circles + margin).
	double MaxDiag = 0.0;
	for (const FTwinRobotSpec& Spec : RobotSpecs)
	{
		MaxDiag = FMath::Max(MaxDiag, FMath::Sqrt(FMath::Square(Spec.Length) + FMath::Square(Spec.Width)));
	}
	const double Clearance = MaxDiag + 0.2;
	if (Config.Traffic.ReleaseDistance <= 0.0)
	{
		Config.Traffic.ReleaseDistance = Clearance;
	}
	if (Config.Traffic.ConflictDistance <= 0.0)
	{
		Config.Traffic.ConflictDistance = Clearance;
	}
	Config.Traffic.bAllowFreeSpaceTransit = Config.NavMode == ETwinNavMode::HybridAmr;
	Traffic.Build(Layout, Graph, Config.Traffic);

	Robots.Reset();
	Orders.Reset();
	Queue.Reset();
	Scheduled.Reset();
	Kpi = FTwinFleetKpi();
	Kpi.NodeWaitSeconds.Init(0.0, Graph.NumNodes());
	Random.Initialize(Config.Seed);
	PickupNodes = Layout.NodesOfKind(TEXT("pickup"));
	StationNodes.Reset();
	StationSeconds.Reset();
	for (const FTwinLayoutStation& Station : Layout.Stations)
	{
		StationNodes.Add(Station.Node);
		StationSeconds.Add(Station.Node, Station.TransferSeconds);
	}
	ChargerNodes.Reset();
	ChargerOwners.Reset();
	for (const int32 DockNode : Layout.NodesOfKind(TEXT("dock")))
	{
		if (Layout.Nodes[DockNode].Id.StartsWith(TEXT("CHG_"), ESearchCase::IgnoreCase))
		{
			ChargerNodes.Add(DockNode);
		}
	}
	if (ChargerNodes.Num() == 0)
	{
		ChargerNodes = Layout.NodesOfKind(TEXT("dock"));
	}
	Doors.Reset();
	for (const FTwinLayoutDoor& LayoutDoor : Layout.Doors)
	{
		FTwinDoorRuntime D;
		D.Id = LayoutDoor.Id;
		D.Node = LayoutDoor.Node;
		D.Center = LayoutDoor.Center;
		D.Size = LayoutDoor.Size;
		D.OpenSeconds = LayoutDoor.OpenSeconds;
		D.HoldSeconds = LayoutDoor.HoldSeconds;
		Doors.Add(MoveTemp(D));
	}
	Cells.Reset();
	for (const FTwinLayoutCell& LayoutCell : Layout.Cells)
	{
		FTwinCellRuntime C;
		C.Id = LayoutCell.Id;
		C.Kind = LayoutCell.Kind;
		C.InputNode = LayoutCell.InputNode;
		C.OutputNode = LayoutCell.OutputNode;
		C.Capacity = FMath::Max(LayoutCell.BufferCapacity, 1);
		C.Buffer = FMath::Clamp(LayoutCell.InitialBuffer, 0, C.Capacity);
		C.LowThreshold = FMath::Clamp(LayoutCell.LowThreshold, 0, C.Capacity);
		C.ConsumePeriodSeconds = FMath::Max(LayoutCell.ConsumePeriodSeconds, 5.0);
		C.ConsumeTimer = C.ConsumePeriodSeconds;
		Cells.Add(MoveTemp(C));
	}
	ActiveMaintenanceZones.Reset();
	Overlapping.Reset();
	SafetyFields.Build(RobotSpec.Safety, RobotSpec.Length, RobotSpec.Width, RobotSpec.Dynamics.MaxDecel);
	Crowd.Setup(Layout.Workers, Config.Workers, Config.Seed);
	if (Config.Workers.Count > 0 && Crowd.Num() == 0)
	{
		UE_LOG(LogTwinFleet, Warning, TEXT("%d workers requested but layout '%s' has no worker routes"), Config.Workers.Count, *Layout.Id);
	}
	WorkerContactPairs.Reset();
	WorkerClosePairs.Reset();
	StaticObstacles.Reset();
	for (const TArray<FTwinLayoutBox>* Boxes : {&Layout.Walls, &Layout.Racks})
	{
		for (const FTwinLayoutBox& Box : *Boxes)
		{
			StaticObstacles.Add(FTwinScanObstacle::MakeBox(Box.Center, Box.Size * 0.5, 0.0));
		}
	}
	DynamicObstacleOverrides.Reset();
	MovingAgents.Reset();
	Events.Reset();
	NextEventSeq = 0;
	PoseHash = 14695981039346656037ull;
	StepCount = 0;
	BuildDynamicStaticObstacles();
	bReady = true;
	UE_LOG(LogTwinFleet, Display, TEXT("Fleet sim: layout '%s' (%d nodes, %d arcs, %d corridors), %d specs (primary '%s'), %.0f Hz, nav %s, charge %s, dispatch %s"),
		*Layout.Id, Graph.NumNodes(), Graph.GetArcs().Num(), Traffic.NumCorridors(), RobotSpecs.Num(), *RobotSpec.Id, RobotSpec.Dynamics.StepHz,
		LexToString(Config.NavMode), LexToString(Config.ChargePolicy), LexToString(Config.DispatchPolicy));
}

bool FTwinFleetSim::IsDynamicObstacleActive(int32 Index) const
{
	if (!Layout.DynamicObstacles.IsValidIndex(Index))
	{
		return false;
	}
	const FTwinLayoutDynamicObstacle& Obs = Layout.DynamicObstacles[Index];
	if (const bool* Override = DynamicObstacleOverrides.Find(Obs.Id))
	{
		return *Override;
	}
	return Obs.IsActiveAt(GetSimTime());
}

void FTwinFleetSim::BuildDynamicStaticObstacles()
{
	ActiveStaticBoxes = StaticObstacles;
	for (int32 Index = 0; Index < Layout.DynamicObstacles.Num(); ++Index)
	{
		if (IsDynamicObstacleActive(Index))
		{
			const FTwinLayoutDynamicObstacle& Obs = Layout.DynamicObstacles[Index];
			ActiveStaticBoxes.Add(FTwinScanObstacle::MakeBox(Obs.Center, Obs.Size * 0.5, 0.0));
		}
	}
}

TArray<int32> FTwinFleetSim::StartNodes(int32 Count) const
{
	TArray<int32> Result;
	for (const TCHAR* Kind : {TEXT("dock"), TEXT("park")})
	{
		for (const int32 Node : Layout.NodesOfKind(Kind))
		{
			if (Result.Num() < Count)
			{
				Result.Add(Node);
			}
		}
	}
	// Then lane nodes spread over the floor; aisle pick points only when the ring is full (large fleets), so the
	// start positions of smaller fleets do not change.
	const TPair<const TCHAR*, double> Passes[] = {{TEXT("waypoint"), 3.0}, {TEXT("pickup"), 2.5}};
	for (const TPair<const TCHAR*, double>& Pass : Passes)
	{
		for (const int32 Node : Layout.NodesOfKind(Pass.Key))
		{
			if (Result.Num() >= Count)
			{
				return Result;
			}
			bool bFar = true;
			for (const int32 Taken : Result)
			{
				bFar &= FVector2D::Distance(Graph.GetPositions()[Node], Graph.GetPositions()[Taken]) > Pass.Value;
			}
			if (bFar)
			{
				Result.Add(Node);
			}
		}
	}
	return Result;
}

const FTwinRobotSpec& FTwinFleetSim::GetRobotSpec(int32 RobotId) const
{
	if (Robots.IsValidIndex(RobotId) && RobotSpecs.IsValidIndex(Robots[RobotId].SpecIndex))
	{
		return RobotSpecs[Robots[RobotId].SpecIndex];
	}
	return RobotSpec;
}

int32 FTwinFleetSim::AddRobot(int32 StartNode, int32 SpecIndex)
{
	if (!bReady || !Layout.Nodes.IsValidIndex(StartNode))
	{
		return INDEX_NONE;
	}
	const int32 Id = Robots.Num();
	Traffic.SetNumRobots(Id + 1);
	if (!Traffic.Place(Id, StartNode))
	{
		Traffic.SetNumRobots(Id);
		return INDEX_NONE;
	}
	FTwinFleetRobot& Robot = Robots.AddDefaulted_GetRef();
	Robot.Id = Id;
	Robot.SpecIndex = RobotSpecs.IsValidIndex(SpecIndex) ? SpecIndex : 0;
	const FTwinRobotSpec& Spec = RobotSpecs[Robot.SpecIndex];
	Robot.Name = FString::Printf(TEXT("AMR-%02d"), Id + 1);
	Robot.Node = StartNode;
	const FTwinLayoutNode& Node = Layout.Nodes[StartNode];
	Robot.State.X = Node.Position.X;
	Robot.State.Y = Node.Position.Y;
	Robot.State.Yaw = FMath::DegreesToRadians(Node.HeadingDeg.Get(0.0));
	Robot.BatterySoc = Config.ChargePolicy != ETwinChargePolicy::Off
		? FMath::Max(0.45, 0.88 - 0.05 * (Id % 5))
		: 1.0;
	if (Node.Kind == TEXT("dock") || Node.Kind == TEXT("park"))
	{
		Robot.HomeNode = StartNode;
	}
	UE_LOG(LogTwinFleet, Display, TEXT("Added %s (%s, cap=%s) at %s, SoC=%.0f%%"),
		*Robot.Name, *Spec.Id, *Spec.Capability, *Node.Id, Robot.BatterySoc * 100.0);
	return Id;
}

int32 FTwinFleetSim::SubmitOrder(const FString& Id, TArray<FTwinTask> Tasks, int32 Priority, const FString& Macro,
	int32 RequiredRobot, const FString& RequiredCapability)
{
	FTwinOrder& Order = Orders.AddDefaulted_GetRef();
	Order.Id = Id.IsEmpty() ? FString::Printf(TEXT("o%05d"), Orders.Num()) : Id;
	Order.Macro = Macro;
	Order.Priority = Priority;
	Order.RequiredRobot = RequiredRobot;
	Order.RequiredCapability = RequiredCapability;
	Order.Tasks = MoveTemp(Tasks);
	Order.CreatedTime = GetSimTime();
	Queue.Add(Orders.Num() - 1);
	++Kpi.OrdersCreated;
	Emit(ETwinFleetEventKind::OrderQueued, RequiredRobot, Orders.Num() - 1, FString::Printf(TEXT("%s queued (%s, priority %d%s)"), *Order.Id,
		Macro.IsEmpty() ? TEXT("tasks") : *Macro, Priority,
		Robots.IsValidIndex(RequiredRobot) ? *FString::Printf(TEXT(", for %s"), *Robots[RequiredRobot].Name) : TEXT("")));
	return Orders.Num() - 1;
}

int32 FTwinFleetSim::SubmitTransport(int32 FromNode, int32 ToNode, int32 Priority)
{
	static const FTwinMacro Transport = FTwinMacro::Transport();
	TArray<FTwinTask> Tasks;
	FString Error;
	Transport.Expand({{TEXT("from"), FromNode}, {TEXT("to"), ToNode}}, Tasks, Error);
	return SubmitOrder(FString(), MoveTemp(Tasks), Priority, Transport.Name);
}

void FTwinFleetSim::ScheduleOrder(double AtSeconds, const FString& Id, TArray<FTwinTask> Tasks, int32 Priority, const FString& Macro,
	int32 RequiredRobot, const FString& RequiredCapability)
{
	FScheduled Entry;
	Entry.RequiredRobot = RequiredRobot;
	Entry.RequiredCapability = RequiredCapability;
	Entry.AtSeconds = AtSeconds;
	Entry.Id = Id;
	Entry.Tasks = MoveTemp(Tasks);
	Entry.Priority = Priority;
	Entry.Macro = Macro;
	int32 Index = Scheduled.Num();
	while (Index > 0 && Scheduled[Index - 1].AtSeconds > AtSeconds)
	{
		--Index;
	}
	Scheduled.Insert(MoveTemp(Entry), Index);
}

void FTwinFleetSim::StepN(int32 NumSteps)
{
	for (int32 Index = 0; Index < NumSteps; ++Index)
	{
		Step();
	}
}

void FTwinFleetSim::Step()
{
	if (!bReady)
	{
		return;
	}
	TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_Step);
	const bool bMeasure = GetSimTime() >= Config.WarmupSeconds;
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_DemandDispatch);
		StepDoors();
		StepCells(bMeasure);
		FeedDemand();
		Dispatch();
	}
	const int32 Num = Robots.Num();
	if (Crowd.Num() > 0)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_Workers);
		// Workers keep walking (also squeezing past a robot) unless the step takes them into a robot body; a step that
		// moves away from a robot they already touch is always allowed.
		Crowd.Step(StepSeconds, [this](const FVector2D& From, const FVector2D& To)
		{
			FTwinWorker Here;
			Here.Position = From;
			FTwinWorker There;
			There.Position = To;
			for (const FTwinFleetRobot& Robot : Robots)
			{
				const double Gap = WorkerGap(There, Robot);
				if (Gap < 0.01 && Gap < WorkerGap(Here, Robot))
				{
					return true;
				}
			}
			return false;
		});
	}
	if (Layout.DynamicObstacles.Num() > 0 || DynamicObstacleOverrides.Num() > 0)
	{
		BuildDynamicStaticObstacles();
	}
	if (IsSafetyOn())
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_Obstacles);
		// Scanners see the robots and workers where they stand at the start of the step.
		Obstacles = ActiveStaticBoxes;
		for (const FTwinFleetRobot& Robot : Robots)
		{
			const FTwinRobotSpec& Spec = GetRobotSpec(Robot.Id);
			Obstacles.Add(FTwinScanObstacle::MakeBox(FVector2D(Robot.State.X, Robot.State.Y), FVector2D(Spec.Length, Spec.Width) * 0.5,
				Robot.State.Yaw, Robot.Id));
		}
		for (const FTwinWorker& Worker : Crowd.GetWorkers())
		{
			Obstacles.Add(FTwinScanObstacle::MakeCircle(Worker.Position, Config.Workers.Radius, WorkerIdBase + Worker.Id));
		}
	}
	if (Config.NavMode == ETwinNavMode::HybridAmr)
	{
		MovingAgents.Reset();
		for (const FTwinFleetRobot& R : Robots)
		{
			const FTwinRobotSpec& Spec = GetRobotSpec(R.Id);
			const double RobotRadius = 0.5 * FMath::Sqrt(FMath::Square(Spec.Length) + FMath::Square(Spec.Width));
			FTwinAvoidAgent A;
			A.Id = R.Id;
			A.Position = FVector2D(R.State.X, R.State.Y);
			A.Velocity = FVector2D(FMath::Cos(R.State.Yaw), FMath::Sin(R.State.Yaw)) * R.State.Speed;
			A.Radius = RobotRadius;
			A.bNonCooperating = false;
			MovingAgents.Add(A);
		}
		for (const FTwinWorker& W : Crowd.GetWorkers())
		{
			const double WSpeed = Layout.Workers.IsValidIndex(W.Route) && W.bWalking ? Layout.Workers[W.Route].Speed : 0.0;
			FTwinAvoidAgent A;
			A.Id = WorkerIdBase + W.Id;
			A.Position = W.Position;
			A.Velocity = FVector2D(FMath::Cos(W.Yaw), FMath::Sin(W.Yaw)) * WSpeed;
			A.Radius = Config.Workers.Radius;
			A.bNonCooperating = true;
			MovingAgents.Add(A);
		}
	}
	const int32 First = Num > 0 ? static_cast<int32>(StepCount % Num) : 0;
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_Robots);
		for (int32 Offset = 0; Offset < Num; ++Offset)
		{
			StepRobot(Robots[(First + Offset) % Num], bMeasure);
		}
	}
	for (FTwinFleetRobot& Robot : Robots)
	{
		StepBattery(Robot, bMeasure);
	}
	if (Traffic.IsEnabled())
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_Deadlocks);
		ResolveDeadlocks(bMeasure);
	}
	if (IsSafetyOn())
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_Interventions);
		CheckInterventions(bMeasure);
	}
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_Collisions);
		CountCollisions(bMeasure);
	}
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_MeasureWorkers);
		MeasureWorkers(bMeasure);
	}
	if (bMeasure)
	{
		Kpi.MeasuredSeconds += StepSeconds;
	}
	++StepCount;
	if (StepCount % HashEverySteps == 0)
	{
		HashPoses();
	}
}

void FTwinFleetSim::FeedDemand()
{
	while (Scheduled.Num() > 0 && Scheduled[0].AtSeconds <= GetSimTime() + 1e-9)
	{
		FScheduled Entry = MoveTemp(Scheduled[0]);
		Scheduled.RemoveAt(0);
		SubmitOrder(Entry.Id, MoveTemp(Entry.Tasks), Entry.Priority, Entry.Macro, Entry.RequiredRobot, Entry.RequiredCapability);
	}
	if (Config.bFactoryJitDemand && Cells.Num() > 0)
	{
		auto CapIfPresent = [this](const FString& Preferred) -> FString
		{
			for (const FTwinFleetRobot& R : Robots)
			{
				if (GetRobotSpec(R.Id).Capability == Preferred)
				{
					return Preferred;
				}
			}
			return FString();
		};
		for (FTwinCellRuntime& Cell : Cells)
		{
			if (Cell.Buffer <= Cell.LowThreshold && !Cell.bReplenishQueued && PickupNodes.Num() > 0 && Cell.InputNode != INDEX_NONE)
			{
				const int32 From = PickupNodes[Random.RandRange(0, PickupNodes.Num() - 1)];
				static const FTwinMacro Transport = FTwinMacro::Transport();
				TArray<FTwinTask> Tasks;
				FString Error;
				if (Transport.Expand({{TEXT("from"), From}, {TEXT("to"), Cell.InputNode}}, Tasks, Error))
				{
					const FString Cap = (Cell.Kind == TEXT("PACK")) ? CapIfPresent(TEXT("pallet")) : CapIfPresent(TEXT("tote"));
					SubmitOrder(FString::Printf(TEXT("jit_%s_%04d"), *Cell.Id, Orders.Num() + 1), MoveTemp(Tasks), 3, TEXT("jit"), INDEX_NONE, Cap);
					Cell.bReplenishQueued = true;
				}
			}
		}
		if (Config.SaturateQueue > 0 && PickupNodes.Num() > 0)
		{
			while (Queue.Num() < Config.SaturateQueue)
			{
				const int32 CellIdx = Random.RandRange(0, Cells.Num() - 1);
				const FTwinCellRuntime& TargetCell = Cells[CellIdx];
				int32 From = PickupNodes[Random.RandRange(0, PickupNodes.Num() - 1)];
				int32 To = TargetCell.InputNode != INDEX_NONE ? TargetCell.InputNode : (StationNodes.Num() > 0 ? StationNodes[0] : PickupNodes[0]);
				FString Cap = CapIfPresent(TEXT("tote"));
				// Mix in warehouse rack -> packing/shipping pallet transfers when stations exist.
				if (StationNodes.Num() > 0 && Random.FRand() < 0.35f)
				{
					const int32 UpstreamIdx = Random.RandRange(0, Cells.Num() - 1);
					From = Cells[UpstreamIdx].OutputNode != INDEX_NONE ? Cells[UpstreamIdx].OutputNode : From;
					To = StationNodes[Random.RandRange(0, StationNodes.Num() - 1)];
					Cap = CapIfPresent(TEXT("pallet"));
				}
				static const FTwinMacro Transport = FTwinMacro::Transport();
				TArray<FTwinTask> Tasks;
				FString Error;
				if (Transport.Expand({{TEXT("from"), From}, {TEXT("to"), To}}, Tasks, Error) && From != To)
				{
					SubmitOrder(FString(), MoveTemp(Tasks), 0, TEXT("factory_flow"), INDEX_NONE, Cap);
				}
				else
				{
					break;
				}
			}
		}
		return;
	}
	if (Config.SaturateQueue <= 0 || PickupNodes.Num() == 0 || StationNodes.Num() == 0)
	{
		return;
	}
	while (Queue.Num() < Config.SaturateQueue)
	{
		const int32 From = PickupNodes[Random.RandRange(0, PickupNodes.Num() - 1)];
		const int32 To = StationNodes[Random.RandRange(0, StationNodes.Num() - 1)];
		SubmitTransport(From, To);
	}
}

bool FTwinFleetSim::RobotMatchesOrder(const FTwinFleetRobot& Robot, const FTwinOrder& Order) const
{
	if (Order.RequiredRobot != INDEX_NONE && Order.RequiredRobot != Robot.Id)
	{
		return false;
	}
	if (!Order.RequiredCapability.IsEmpty())
	{
		const FString& Cap = GetRobotSpec(Robot.Id).Capability;
		if (!Cap.IsEmpty() && Cap != Order.RequiredCapability)
		{
			return false;
		}
	}
	return true;
}

void FTwinFleetSim::Dispatch()
{
	if (Queue.Num() == 0)
	{
		return;
	}
	int32 ChargingCount = 0;
	for (const FTwinFleetRobot& R : Robots)
	{
		if (R.Activity == ETwinRobotActivity::Charge || R.bGoingToCharge)
		{
			++ChargingCount;
		}
	}
	const int32 MaxOppChargers = FMath::Min(ChargerNodes.Num(), FMath::Max(1, Robots.Num() / 3));
	int32 ReservedChargers = ChargerOwners.Num();

	TArray<int32> Idle;
	for (const FTwinFleetRobot& Robot : Robots)
	{
		if (Robot.Activity == ETwinRobotActivity::Idle && !Robot.Follower.IsActive() && Robot.DetourNode == INDEX_NONE
			&& !Robot.bPaused && !Robot.bFaulted && !Robot.bGoingToCharge)
		{
			const FTwinRobotSpec& Spec = GetRobotSpec(Robot.Id);
			if (Config.ChargePolicy != ETwinChargePolicy::Off && Robot.BatterySoc <= Spec.Battery.CriticalSoc)
			{
				continue;
			}
			if (Config.ChargePolicy == ETwinChargePolicy::Opportunity && !Robot.bCarryingPayload
				&& Robot.BatterySoc < Spec.Battery.OpportunitySoc
				&& ReservedChargers < ChargerNodes.Num() && ChargingCount < MaxOppChargers)
			{
				++ChargingCount;
				++ReservedChargers;
				continue;
			}
			Idle.Add(Robot.Id);
		}
	}
	if (Idle.Num() == 0)
	{
		return;
	}
	const double Now = GetSimTime();
	TArray<int32> Sorted = Queue;
	if (Config.DispatchPolicy == ETwinDispatchPolicy::SmartFms)
	{
		Algo::StableSort(Sorted, [this, Now](int32 A, int32 B)
		{
			const double ScoreA = Orders[A].Priority * 40.0 + (Now - Orders[A].CreatedTime) * 0.5;
			const double ScoreB = Orders[B].Priority * 40.0 + (Now - Orders[B].CreatedTime) * 0.5;
			return ScoreA > ScoreB;
		});
	}
	else
	{
		// Priority first, then FIFO (the queue is in creation order; the sort is stable).
		Algo::StableSort(Sorted, [this](int32 A, int32 B) { return Orders[A].Priority > Orders[B].Priority; });
	}
	const TSet<int32> DynBlocked = DynamicBlockedEdges();
	for (const int32 OrderIndex : Sorted)
	{
		if (Idle.Num() == 0)
		{
			break;
		}
		FTwinOrder& Order = Orders[OrderIndex];
		int32 Target = INDEX_NONE;
		for (const FTwinTask& Task : Order.Tasks)
		{
			if (Task.Kind != ETwinTaskKind::Wait)
			{
				Target = Task.Node;
				break;
			}
		}
		int32 Best = INDEX_NONE;
		double BestScore = TNumericLimits<double>::Max();
		for (const int32 RobotId : Idle)
		{
			if (!RobotMatchesOrder(Robots[RobotId], Order))
			{
				continue;
			}
			double Seconds = 0.0;
			TArray<int32> Path;
			if (Target == INDEX_NONE || Graph.FindPath(Robots[RobotId].Node, Target, Path, &Seconds, nullptr, nullptr,
				DynBlocked.Num() > 0 ? &DynBlocked : nullptr))
			{
				double Score = Seconds;
				if (Config.DispatchPolicy == ETwinDispatchPolicy::SmartFms)
				{
					int32 Congestion = 0;
					for (const int32 PathNode : Path)
					{
						const int32 Owner = Traffic.NodeOwner(PathNode);
						if (Owner != INDEX_NONE && Owner != RobotId)
						{
							++Congestion;
						}
					}
					const double SocMargin = Config.ChargePolicy != ETwinChargePolicy::Off ? (Robots[RobotId].BatterySoc - 0.35) : 0.5;
					const double CapAffinity = (!Order.RequiredCapability.IsEmpty() && GetRobotSpec(RobotId).Capability == Order.RequiredCapability) ? -4.0 : 0.0;
					Score = Seconds + Congestion * 4.0 - SocMargin * 6.0 + CapAffinity;
				}
				if (Score < BestScore)
				{
					BestScore = Score;
					Best = RobotId;
				}
			}
		}
		if (Best == INDEX_NONE)
		{
			continue; // unreachable or capability mismatch right now
		}
		FTwinFleetRobot& Robot = Robots[Best];
		Order.State = ETwinOrderState::Assigned;
		Order.Robot = Best;
		Order.AssignedTime = GetSimTime();
		Robot.Order = OrderIndex;
		Robot.TaskIndex = 0;
		Robot.IdleSeconds = 0.0;
		Queue.Remove(OrderIndex);
		Idle.Remove(Best);
		Emit(ETwinFleetEventKind::OrderAssigned, Best, OrderIndex, FString::Printf(TEXT("%s -> %s (waited %.0f s)"), *Order.Id, *Robot.Name,
			Order.AssignedTime - Order.CreatedTime));
		StartTask(Robot);
	}
}

bool FTwinFleetSim::NavigateTo(FTwinFleetRobot& Robot, int32 Goal, const TSet<int32>* Avoid,
	const TMap<int32, double>* EdgePenalties, const TSet<int32>* BlockedEdges)
{
	TSet<int32> MergedBlocked = DynamicBlockedEdges();
	const TSet<int32>* UseBlocked = nullptr;
	if (BlockedEdges && MergedBlocked.Num() > 0)
	{
		MergedBlocked.Append(*BlockedEdges);
		UseBlocked = &MergedBlocked;
	}
	else if (BlockedEdges)
	{
		UseBlocked = BlockedEdges;
	}
	else if (MergedBlocked.Num() > 0)
	{
		UseBlocked = &MergedBlocked;
	}

	TArray<int32> PathNodes;
	if (Goal == Robot.Node || !Graph.FindPath(Robot.Node, Goal, PathNodes, nullptr, Avoid, EdgePenalties, UseBlocked) || PathNodes.Num() < 2)
	{
		return false;
	}
	TArray<FVector2D> Points;
	TArray<double> Limits;
	for (int32 Index = 0; Index < PathNodes.Num(); ++Index)
	{
		Points.Add(Graph.GetPositions()[PathNodes[Index]]);
		if (Index + 1 < PathNodes.Num())
		{
			const FTwinGraphArc* Arc = Graph.FindArc(PathNodes[Index], PathNodes[Index + 1]);
			Limits.Add(Arc ? Arc->SpeedLimit : 0.0);
		}
	}
	Points[0] = FVector2D(Robot.State.X, Robot.State.Y);
	TOptional<double> FinalYaw;
	if (Layout.Nodes[Goal].HeadingDeg.IsSet())
	{
		FinalYaw = FMath::DegreesToRadians(Layout.Nodes[Goal].HeadingDeg.GetValue());
	}
	Robot.Follower.SetPath(MoveTemp(Points), MoveTemp(Limits), FinalYaw);
	Robot.PathNodes = MoveTemp(PathNodes);
	Robot.GoalNode = Goal;
	Robot.Safety.Reset();
	if (Traffic.IsEnabled())
	{
		Traffic.ReleaseAllBut(Robot.Id, Robot.Node, FVector2D(Robot.State.X, Robot.State.Y));
		Robot.Follower.SetHold(0);
	}
	return true;
}

double FTwinFleetSim::EdgeLateralTolerance(int32 RobotIndex, int32 FromNode, int32 ToNode, const FVector2D& Pos, const FVector2D& Target) const
{
	if (Layout.IsInFreeSpace(Pos) || Layout.IsInFreeSpace(Target))
	{
		return 3.0;
	}
	if (const FTwinGraphArc* Arc = Graph.FindArc(FromNode, ToNode))
	{
		if (Layout.Edges.IsValidIndex(Arc->Edge))
		{
			return Layout.Edges[Arc->Edge].CorridorTolerance;
		}
	}
	return 0.0;
}

bool FTwinFleetSim::TryDynamicReroute(FTwinFleetRobot& Robot)
{
	if (Robot.GoalNode == INDEX_NONE || Robot.Node == Robot.GoalNode)
	{
		return false;
	}
	const FTwinRobotSpec& Spec = GetRobotSpec(Robot.Id);
	TMap<int32, double> EdgePenalties;
	TSet<int32> BlockedEdges = DynamicBlockedEdges();
	for (const FTwinFleetRobot& Other : Robots)
	{
		if (Other.Id == Robot.Id)
		{
			continue;
		}
		if (Other.PathNodes.IsValidIndex(Other.Follower.GetSegment()) && Other.PathNodes.IsValidIndex(Other.Follower.GetSegment() + 1))
		{
			if (const FTwinGraphArc* Arc = Graph.FindArc(Other.PathNodes[Other.Follower.GetSegment()], Other.PathNodes[Other.Follower.GetSegment() + 1]))
			{
				EdgePenalties.FindOrAdd(Arc->Edge) += 12.0;
			}
		}
	}
	// Penalize or block narrow edges directly obstructed by active dynamic obstacles.
	for (int32 EdgeIndex = 0; EdgeIndex < Layout.Edges.Num(); ++EdgeIndex)
	{
		const FTwinLayoutEdge& Edge = Layout.Edges[EdgeIndex];
		const FVector2D A = Graph.GetPositions()[Edge.A];
		const FVector2D B = Graph.GetPositions()[Edge.B];
		for (int32 ObsIdx = 0; ObsIdx < Layout.DynamicObstacles.Num(); ++ObsIdx)
		{
			if (!IsDynamicObstacleActive(ObsIdx))
			{
				continue;
			}
			const FTwinLayoutDynamicObstacle& Obs = Layout.DynamicObstacles[ObsIdx];
			const double Margin = 0.5 * FMath::Max(Obs.Size.X, Obs.Size.Y) + 0.5 * Spec.Width + 0.1;
			if (PointSegmentDistSq(Obs.Center, A, B) < Margin * Margin)
			{
				if (Edge.CorridorTolerance < 0.8 && !Layout.IsInFreeSpace(Obs.Center))
				{
					BlockedEdges.Add(EdgeIndex);
				}
				else
				{
					EdgePenalties.FindOrAdd(EdgeIndex) += 15.0;
				}
			}
		}
	}
	if (Traffic.IsEnabled())
	{
		for (int32 EdgeIndex = 0; EdgeIndex < Layout.Edges.Num(); ++EdgeIndex)
		{
			const FTwinLayoutEdge& Edge = Layout.Edges[EdgeIndex];
			const int32 OwnerA = Traffic.NodeOwner(Edge.A);
			const int32 OwnerB = Traffic.NodeOwner(Edge.B);
			if ((OwnerA != INDEX_NONE && OwnerA != Robot.Id) || (OwnerB != INDEX_NONE && OwnerB != Robot.Id))
			{
				EdgePenalties.FindOrAdd(EdgeIndex) += 20.0;
			}
		}
	}
	if (EdgePenalties.Num() == 0 && BlockedEdges.Num() == 0)
	{
		return false;
	}
	TArray<int32> CandidateNodes;
	if (!Graph.FindPath(Robot.Node, Robot.GoalNode, CandidateNodes, nullptr, nullptr, &EdgePenalties, &BlockedEdges) || CandidateNodes.Num() < 2)
	{
		return false;
	}
	const int32 CurSeg = FMath::Max(Robot.Follower.GetSegment(), 0);
	bool bDifferent = (Robot.PathNodes.Num() - CurSeg) != CandidateNodes.Num();
	if (!bDifferent)
	{
		for (int32 i = 0; i < CandidateNodes.Num(); ++i)
		{
			if (Robot.PathNodes[CurSeg + i] != CandidateNodes[i])
			{
				bDifferent = true;
				break;
			}
		}
	}
	if (!bDifferent)
	{
		return false;
	}
	Robot.LastRerouteTime = GetSimTime();
	if (NavigateTo(Robot, Robot.GoalNode, nullptr, &EdgePenalties, &BlockedEdges))
	{
		++Robot.DynamicReroutes;
		return true;
	}
	return false;
}

void FTwinFleetSim::StepRobot(FTwinFleetRobot& Robot, bool bMeasure)
{
	const FTwinRobotSpec& Spec = GetRobotSpec(Robot.Id);
	const FVector2D Before(Robot.State.X, Robot.State.Y);
	if (Robot.Order != INDEX_NONE)
	{
		Robot.BusySeconds += StepSeconds;
		if (bMeasure)
		{
			Kpi.BusySeconds += StepSeconds;
		}
	}

	if (Robot.bFaulted || Robot.bPaused)
	{
		Robot.LastCommand = FTwinDiffDriveCommand();
		Robot.bAvoiding = false;
		Robot.AvoidVector = FVector2D::ZeroVector;
		Robot.State = TwinDiffDrive::Step(Robot.State, Robot.LastCommand, Spec.Dynamics, StepSeconds);
		if (!Robot.Follower.IsActive())
		{
			Robot.Activity = Robot.bFaulted ? ETwinRobotActivity::Fault : ETwinRobotActivity::Paused;
		}
		return;
	}

	if (Robot.Follower.IsActive())
	{
		if (Traffic.IsEnabled())
		{
			TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_TrafficAdvance);
			const int32 Hold = Traffic.Advance(Robot.Id, Robot.PathNodes, Robot.Follower.GetSegment(), FMath::Max(Robot.Follower.GetHold(), 0));
			Robot.Follower.SetHold(Hold);
		}
		FTwinFollowerParams FollowerParams = Spec.Follower;
		FollowerParams.bSmoothCorners = (Config.NavMode == ETwinNavMode::HybridAmr);
		Robot.LastCommand = Robot.Follower.Update(Robot.State, Spec.Dynamics, FollowerParams);

		const bool bWasAvoiding = Robot.bAvoiding;
		Robot.bAvoiding = false;
		Robot.AvoidVector = FVector2D::ZeroVector;
		if (Config.NavMode == ETwinNavMode::HybridAmr && Robot.Follower.GetMode() == ETwinFollowerMode::Drive
			&& !IsWaiting(Robot) && Robot.AvoidStuckSeconds <= 5.0)
		{
			FVector2D TargetPt;
			double DesiredSpeed = 0.0;
			if (Robot.Follower.ComputeGuidance(Robot.State, Spec.Dynamics, FollowerParams, TargetPt, DesiredSpeed))
			{
				const int32 Seg = Robot.Follower.GetSegment();
				if (Robot.PathNodes.IsValidIndex(Seg) && Robot.PathNodes.IsValidIndex(Seg + 1))
				{
					const int32 N0 = Robot.PathNodes[Seg];
					const int32 N1 = Robot.PathNodes[Seg + 1];
					const FVector2D Pos(Robot.State.X, Robot.State.Y);
					const double Tol = EdgeLateralTolerance(Robot.Id, N0, N1, Pos, TargetPt);
					if (Tol > 0.15)
					{
						FTwinLocalAvoidanceInput AvoidIn;
						AvoidIn.SelfId = Robot.Id;
						AvoidIn.State = Robot.State;
						AvoidIn.RobotLength = Spec.Length;
						AvoidIn.RobotWidth = Spec.Width;
						AvoidIn.Dynamics = Spec.Dynamics;
						AvoidIn.StepSeconds = StepSeconds;
						AvoidIn.TargetPoint = TargetPt;
						AvoidIn.DesiredSpeed = DesiredSpeed;
						AvoidIn.LaneA = Graph.GetPositions()[N0];
						AvoidIn.LaneB = Graph.GetPositions()[N1];
						AvoidIn.AllowedLateralDeviation = Tol;
						AvoidIn.MovingAgents = &MovingAgents;
						AvoidIn.StaticBoxes = &ActiveStaticBoxes;
						FTwinLocalAvoidanceOutput AvoidOut;
						FTwinLocalAvoidance::ComputeCommand(AvoidIn, AvoidOut);
						Robot.LastCommand = AvoidOut.Command;
						Robot.bAvoiding = AvoidOut.bAvoiding;
						Robot.AvoidVector = AvoidOut.AvoidVelocity;
					}
				}
			}
		}
		if (Robot.bAvoiding && FMath::Abs(Robot.State.Speed) < 0.08)
		{
			Robot.AvoidStuckSeconds += StepSeconds;
		}
		else if (FMath::Abs(Robot.State.Speed) > 0.15)
		{
			Robot.AvoidStuckSeconds = 0.0;
		}
		if (Robot.bAvoiding)
		{
			if (bMeasure)
			{
				Kpi.LocalAvoidanceSeconds += StepSeconds;
			}
			if (!bWasAvoiding)
			{
				++Robot.LocalDetours;
				if (bMeasure)
				{
					++Kpi.LocalDetours;
				}
			}
		}

		if (IsDoorBlocked(Robot))
		{
			Robot.LastCommand = FTwinDiffDriveCommand();
			if (bMeasure)
			{
				Kpi.DoorWaitSeconds += StepSeconds;
			}
		}

		if (IsSafetyOn())
		{
			ApplySafety(Robot, bMeasure);
		}
		if (Config.NavMode == ETwinNavMode::HybridAmr && Robot.BackUpLeft <= 0.0 && Robot.Follower.GetMode() == ETwinFollowerMode::Rotate
			&& Robot.Safety.bProtectiveHit && Robot.Safety.Intruders.Num() == 0)
		{
			Robot.BackUpLeft = 1.2;
		}
		if (Robot.BackUpLeft > 0.0)
		{
			const FVector2D RearPt(
				Robot.State.X - FMath::Cos(Robot.State.Yaw) * (0.5 * Spec.Length + 0.18),
				Robot.State.Y - FMath::Sin(Robot.State.Yaw) * (0.5 * Spec.Length + 0.18));
			const double RearMargin = 0.5 * Spec.Width + 0.10;
			bool bRearClear = true;
			for (const FTwinScanObstacle& Box : ActiveStaticBoxes)
			{
				if (Box.Shape == FTwinScanObstacle::EShape::Box)
				{
					const FVector2D Rel = RearPt - Box.Center;
					if (FMath::Abs(Rel.X) < Box.HalfSize.X + RearMargin && FMath::Abs(Rel.Y) < Box.HalfSize.Y + RearMargin)
					{
						bRearClear = false;
						break;
					}
				}
			}
			if (bRearClear)
			{
				Robot.LastCommand.Speed = -0.25;
				Robot.LastCommand.YawRate = 0.0;
				Robot.BackUpLeft -= StepSeconds;
				if (Robot.BackUpLeft <= 0.0)
				{
					Robot.BackUpLeft = 0.0;
					Robot.Safety.Reset();
				}
			}
			else
			{
				Robot.BackUpLeft = 0.0;
			}
		}
		if (Config.NavMode == ETwinNavMode::HybridAmr && Robot.GoalNode != INDEX_NONE && (GetSimTime() - Robot.LastRerouteTime >= 8.0))
		{
			const bool bHeldLong = IsWaiting(Robot) && Traffic.GetRobot(Robot.Id).WaitSeconds > 3.5;
			const bool bSafetyLong = Robot.Safety.State == ETwinSafetyState::Protective && Robot.Safety.ProtectiveSeconds > 2.5;
			const bool bAvoidStuck = Robot.AvoidStuckSeconds > 3.0;
			if ((bHeldLong || bSafetyLong || bAvoidStuck) && TryDynamicReroute(Robot))
			{
				Robot.AvoidStuckSeconds = 0.0;
				if (bMeasure)
				{
					++Kpi.DynamicReroutes;
				}
			}
		}
		Robot.State = TwinDiffDrive::Step(Robot.State, Robot.LastCommand, Spec.Dynamics, StepSeconds);
		const double Moved = FVector2D::Distance(Before, FVector2D(Robot.State.X, Robot.State.Y));
		Robot.DrivenDistance += Moved;
		if (bMeasure)
		{
			Kpi.DrivenMeters += Moved;
		}
		if (Robot.PathNodes.IsValidIndex(Robot.Follower.GetSegment()))
		{
			Robot.Node = Robot.PathNodes[Robot.Follower.GetSegment()];
		}
		const bool bWaiting = IsWaiting(Robot);
		if (Traffic.IsEnabled())
		{
			Traffic.ReleaseBehind(Robot.Id, FVector2D(Robot.State.X, Robot.State.Y), Robot.PathNodes, Robot.Follower.GetSegment(), Robot.Follower.GetHold());
			Traffic.NoteWaiting(Robot.Id, bWaiting, StepSeconds);
		}
		if (bWaiting)
		{
			Robot.WaitSeconds += StepSeconds;
			if (bMeasure)
			{
				Kpi.TrafficWaitSeconds += StepSeconds;
			}
		}
		const bool bSafetyStop = !bWaiting && Robot.Safety.State == ETwinSafetyState::Protective;
		if ((bWaiting || bSafetyStop) && bMeasure)
		{
			Kpi.NodeWaitSeconds[Robot.Node] += StepSeconds;
		}
		if (Robot.Follower.IsDone())
		{
			OnArrived(Robot);
		}
		return;
	}

	if (Traffic.IsEnabled())
	{
		Traffic.NoteWaiting(Robot.Id, false, StepSeconds);
	}
	if (Robot.Activity == ETwinRobotActivity::Work)
	{
		Robot.WorkLeft -= StepSeconds;
		if (Robot.WorkLeft <= 1e-9)
		{
			FinishTask(Robot);
		}
	}
	else if (Robot.Activity == ETwinRobotActivity::Recover)
	{
		if (bMeasure)
		{
			Kpi.RecoverSeconds += StepSeconds;
		}
		Robot.RecoverLeft -= StepSeconds;
		if (Robot.RecoverLeft <= 1e-9)
		{
			if (Robot.Order != INDEX_NONE)
			{
				StartTask(Robot, nullptr);
			}
			else
			{
				Robot.Activity = ETwinRobotActivity::Idle;
				Robot.IdleSeconds = 0.0;
			}
		}
	}
	else if (Robot.Activity == ETwinRobotActivity::Idle)
	{
		Robot.IdleSeconds += StepSeconds;
		const double ReturnDelay = Layout.Nodes[Robot.Node].Kind == TEXT("station") ? 1.0 : Config.IdleReturnSeconds;
		if (Robot.IdleSeconds >= ReturnDelay)
		{
			Robot.IdleSeconds = 0.0;
			ReturnHome(Robot);
		}
	}
}

void FTwinFleetSim::OnArrived(FTwinFleetRobot& Robot)
{
	Robot.Node = Robot.GoalNode;
	Robot.GoalNode = INDEX_NONE;
	Robot.PathNodes.Reset();
	Robot.Follower.Clear();
	Robot.State.Speed = 0.0;
	Robot.State.YawRate = 0.0;
	Traffic.ReleaseAllBut(Robot.Id, Robot.Node, FVector2D(Robot.State.X, Robot.State.Y));

	if (Robot.DetourNode != INDEX_NONE)
	{
		// Out of the way after a deadlock: resume, avoiding corridors other robots hold right now.
		Robot.DetourNode = INDEX_NONE;
		const TSet<int32> Avoid = LockedInteriorsExcept(Robot.Id);
		if (Robot.Activity == ETwinRobotActivity::Travel)
		{
			StartTask(Robot, &Avoid);
		}
		else if (Robot.Activity == ETwinRobotActivity::Return)
		{
			Robot.Activity = ETwinRobotActivity::Idle;
		}
		return;
	}
	if (Robot.bGoingToCharge)
	{
		Robot.bGoingToCharge = false;
		Robot.Activity = ETwinRobotActivity::Charge;
		Robot.IdleSeconds = 0.0;
		return;
	}
	switch (Robot.Activity)
	{
	case ETwinRobotActivity::Travel:
		BeginWork(Robot);
		break;
	case ETwinRobotActivity::Return:
		Robot.Activity = ETwinRobotActivity::Idle;
		Robot.IdleSeconds = 0.0;
		break;
	default:
		break;
	}
}

void FTwinFleetSim::StartTask(FTwinFleetRobot& Robot, const TSet<int32>* Avoid)
{
	const FTwinTask& Task = Orders[Robot.Order].Tasks[Robot.TaskIndex];
	if (Task.Kind == ETwinTaskKind::Wait || Task.Node == Robot.Node)
	{
		BeginWork(Robot);
		return;
	}
	if (NavigateTo(Robot, Task.Node, Avoid) || (Avoid && NavigateTo(Robot, Task.Node)))
	{
		Robot.Activity = ETwinRobotActivity::Travel;
		return;
	}
	FailOrder(Robot, FString::Printf(TEXT("no path %s -> %s"), *Layout.Nodes[Robot.Node].Id, *Layout.Nodes[Task.Node].Id));
}

void FTwinFleetSim::BeginWork(FTwinFleetRobot& Robot)
{
	const FTwinTask& Task = Orders[Robot.Order].Tasks[Robot.TaskIndex];
	double Seconds = Task.Seconds;
	if (Seconds <= 0.0)
	{
		switch (Task.Kind)
		{
		case ETwinTaskKind::Pickup:
			Seconds = Config.PickSeconds;
			break;
		case ETwinTaskKind::Drop:
			Seconds = StationSeconds.Contains(Task.Node) ? StationSeconds[Task.Node] : Config.DropSeconds;
			break;
		default:
			Seconds = 0.0;
			break;
		}
	}
	Robot.Activity = ETwinRobotActivity::Work;
	Robot.WorkLeft = Seconds;
	if (Seconds <= 0.0)
	{
		FinishTask(Robot);
	}
}

void FTwinFleetSim::FinishTask(FTwinFleetRobot& Robot)
{
	FTwinOrder& Order = Orders[Robot.Order];
	if (Order.Tasks.IsValidIndex(Robot.TaskIndex))
	{
		const FTwinTask& DoneTask = Order.Tasks[Robot.TaskIndex];
		if (DoneTask.Kind == ETwinTaskKind::Pickup)
		{
			Robot.bCarryingPayload = true;
		}
		else if (DoneTask.Kind == ETwinTaskKind::Drop)
		{
			Robot.bCarryingPayload = false;
			OnCellDelivery(DoneTask.Node);
		}
	}
	if (++Robot.TaskIndex < Order.Tasks.Num())
	{
		StartTask(Robot);
		return;
	}
	Order.State = ETwinOrderState::Done;
	Order.DoneTime = GetSimTime();
	++Robot.OrdersDone;
	if (Order.DoneTime >= Config.WarmupSeconds)
	{
		++Kpi.OrdersDone;
		Kpi.CycleSecondsSum += Order.DoneTime - Order.AssignedTime;
		Kpi.QueueSecondsSum += Order.AssignedTime - Order.CreatedTime;
	}
	Emit(ETwinFleetEventKind::OrderDone, Robot.Id, Robot.Order, FString::Printf(TEXT("%s done by %s (cycle %.0f s)"), *Order.Id, *Robot.Name,
		Order.DoneTime - Order.AssignedTime));
	Robot.Order = INDEX_NONE;
	Robot.TaskIndex = 0;
	Robot.Activity = ETwinRobotActivity::Idle;
	Robot.IdleSeconds = 0.0;
}

void FTwinFleetSim::FailOrder(FTwinFleetRobot& Robot, const FString& Reason)
{
	FTwinOrder& Order = Orders[Robot.Order];
	Order.State = ETwinOrderState::Failed;
	Order.DoneTime = GetSimTime();
	Order.FailReason = Reason;
	++Kpi.OrdersFailed;
	UE_LOG(LogTwinFleet, Warning, TEXT("%s: order %s failed: %s"), *Robot.Name, *Order.Id, *Reason);
	Emit(ETwinFleetEventKind::OrderFailed, Robot.Id, Robot.Order, FString::Printf(TEXT("%s failed on %s: %s"), *Order.Id, *Robot.Name, *Reason));
	Robot.Order = INDEX_NONE;
	Robot.TaskIndex = 0;
	Robot.bCarryingPayload = false;
	Robot.Activity = ETwinRobotActivity::Idle;
	Robot.IdleSeconds = 0.0;
}

bool FTwinFleetSim::IsClaimed(int32 Node, int32 ExceptRobot) const
{
	for (const FTwinFleetRobot& Other : Robots)
	{
		if (Other.Id != ExceptRobot && (Other.Node == Node || Other.GoalNode == Node || Other.DetourNode == Node))
		{
			return true;
		}
	}
	const int32 Owner = Traffic.NodeOwner(Node);
	return Owner != INDEX_NONE && Owner != ExceptRobot;
}

bool FTwinFleetSim::ReturnHome(FTwinFleetRobot& Robot, const TSet<int32>* Exclude)
{
	auto Usable = [&](int32 Node)
	{
		return Node != INDEX_NONE && !IsClaimed(Node, Robot.Id) && !(Exclude && Exclude->Contains(Node));
	};
	if (Robot.HomeNode != INDEX_NONE && Robot.Node == Robot.HomeNode && !(Exclude && Exclude->Contains(Robot.Node)))
	{
		return false; // already home
	}
	int32 Target = Usable(Robot.HomeNode) ? Robot.HomeNode : INDEX_NONE;
	if (Target == INDEX_NONE)
	{
		const FString& Kind = Layout.Nodes[Robot.Node].Kind;
		if ((Kind == TEXT("dock") || Kind == TEXT("park")) && !(Exclude && Exclude->Contains(Robot.Node)))
		{
			return false; // already on a free spot
		}
		double Best = TNumericLimits<double>::Max();
		for (const TCHAR* SpotKind : {TEXT("park"), TEXT("dock")})
		{
			for (const int32 Node : Layout.NodesOfKind(SpotKind))
			{
				const double Distance = FVector2D::Distance(Graph.GetPositions()[Node], FVector2D(Robot.State.X, Robot.State.Y));
				if (Usable(Node) && Distance < Best)
				{
					Best = Distance;
					Target = Node;
				}
			}
		}
	}
	if (Target == INDEX_NONE || !NavigateTo(Robot, Target))
	{
		return false;
	}
	Robot.Activity = ETwinRobotActivity::Return;
	return true;
}

bool FTwinFleetSim::Yields(const FTwinFleetRobot& A, const FTwinFleetRobot& B) const
{
	const int32 PA = A.Order != INDEX_NONE ? Orders[A.Order].Priority : TNumericLimits<int32>::Lowest();
	const int32 PB = B.Order != INDEX_NONE ? Orders[B.Order].Priority : TNumericLimits<int32>::Lowest();
	if (PA != PB)
	{
		return PA < PB;
	}
	const double TA = A.Order != INDEX_NONE ? Orders[A.Order].AssignedTime : TNumericLimits<double>::Max();
	const double TB = B.Order != INDEX_NONE ? Orders[B.Order].AssignedTime : TNumericLimits<double>::Max();
	if (TA != TB)
	{
		return TA > TB;
	}
	return A.Id > B.Id;
}

TSet<int32> FTwinFleetSim::RemainingPathNodes(const TArray<int32>& RobotIds) const
{
	TSet<int32> Result;
	for (const int32 Id : RobotIds)
	{
		const FTwinFleetRobot& Robot = Robots[Id];
		const int32 From = FMath::Max(Robot.Follower.GetSegment(), 0);
		for (int32 Index = From; Index < Robot.PathNodes.Num(); ++Index)
		{
			Result.Add(Robot.PathNodes[Index]);
			// Whole two-way corridors on the way (a refuge inside one, or at its mouth, would block it).
			if (Index + 1 < Robot.PathNodes.Num())
			{
				const int32 Corridor = Traffic.CorridorOfArc(Robot.PathNodes[Index], Robot.PathNodes[Index + 1]);
				if (Corridor != INDEX_NONE)
				{
					Result.Append(Traffic.CorridorNodes(Corridor));
				}
			}
		}
		Result.Add(Robot.Node);
	}
	return Result;
}

TSet<int32> FTwinFleetSim::LockedInteriorsExcept(int32 RobotId) const
{
	TSet<int32> Result;
	for (int32 Corridor = 0; Corridor < Traffic.NumCorridors(); ++Corridor)
	{
		const int32 Owner = Traffic.CorridorOwner(Corridor);
		if (Owner != INDEX_NONE && Owner != RobotId)
		{
			Result.Append(Traffic.CorridorInteriors(Corridor));
		}
	}
	return Result;
}

int32 FTwinFleetSim::FindRefuge(const FTwinFleetRobot& Robot, const TArray<int32>& Others, TSet<int32>& OutBlocked) const
{
	// Do not drive through anything another robot holds; do not stop on the others' way.
	OutBlocked = Traffic.NodesHeldBy(Others);
	for (const FTwinFleetRobot& Other : Robots)
	{
		if (Other.Id != Robot.Id)
		{
			OutBlocked.Append(Traffic.GetRobot(Other.Id).Nodes);
		}
	}
	OutBlocked.Remove(Robot.Node);
	const TSet<int32> OnTheirWay = RemainingPathNodes(Others);
	TArray<double> Seconds;
	Graph.TravelTimes(Robot.Node, Seconds, &OutBlocked);
	int32 Best = INDEX_NONE;
	for (int32 Node = 0; Node < Seconds.Num(); ++Node)
	{
		if (Node == Robot.Node || Seconds[Node] == TNumericLimits<double>::Max() || OnTheirWay.Contains(Node) || IsClaimed(Node, Robot.Id))
		{
			continue;
		}
		const int32 Corridor = Traffic.InteriorCorridor(Node);
		if (Corridor != INDEX_NONE && Traffic.CorridorOwner(Corridor) != INDEX_NONE && Traffic.CorridorOwner(Corridor) != Robot.Id)
		{
			continue;
		}
		if (Best == INDEX_NONE || Seconds[Node] < Seconds[Best])
		{
			Best = Node;
		}
	}
	return Best;
}

int32 FTwinFleetSim::TryUnblock(FTwinFleetRobot& Victim, const TArray<int32>& Others, bool bAllowReplan)
{
	if (!Victim.Follower.IsActive() || Victim.GoalNode == INDEX_NONE)
	{
		return 0;
	}
	// 1) Another way to the same goal around what the others hold.
	const TSet<int32> Held = Traffic.NodesHeldBy(Others);
	const int32 Goal = Victim.DetourNode != INDEX_NONE ? Victim.DetourNode : Victim.GoalNode;
	if (bAllowReplan && !Held.Contains(Goal) && NavigateTo(Victim, Goal, &Held))
	{
		return 1;
	}
	// 2) Step aside to the nearest free node off their way, then resume.
	TSet<int32> Blocked;
	const int32 Refuge = FindRefuge(Victim, Others, Blocked);
	if (Refuge != INDEX_NONE && NavigateTo(Victim, Refuge, &Blocked))
	{
		Victim.DetourNode = Refuge;
		return 2;
	}
	return 0;
}

void FTwinFleetSim::ResolveDeadlocks(bool bMeasure)
{
	TArray<int32> Cycle;
	if (Traffic.FindCycle(Cycle))
	{
		if (bMeasure)
		{
			++Kpi.Deadlocks;
		}
		const double Now = GetSimTime();
		auto Recent = [this, Now](int32 Id) { return Now - Robots[Id].LastGaveWay < RepeatVictimSeconds; };
		TArray<int32> Candidates = Cycle;
		Candidates.Sort([this, &Recent](int32 A, int32 B)
		{
			return Recent(A) != Recent(B) ? !Recent(A) : Yields(Robots[A], Robots[B]);
		});
		for (const int32 Id : Cycle)
		{
			++Robots[Id].Deadlocks;
		}
		int32 Result = 0;
		int32 Victim = INDEX_NONE;
		for (const int32 VictimId : Candidates)
		{
			TArray<int32> Others = Cycle;
			Others.Remove(VictimId);
			Result = TryUnblock(Robots[VictimId], Others, !Recent(VictimId));
			if (Result != 0)
			{
				Robots[VictimId].LastGaveWay = Now;
				Victim = VictimId;
				break;
			}
		}
		FString Members;
		for (const int32 Id : Cycle)
		{
			Members += FString::Printf(TEXT(" %s@%s"), *Robots[Id].Name, *Layout.Nodes[Robots[Id].Node].Id);
		}
		const FString Outcome = Victim == INDEX_NONE ? FString(TEXT("unresolved"))
			: FString::Printf(TEXT("%s %s"), *Robots[Victim].Name, Result == 1 ? TEXT("replanned") : TEXT("evacuates"));
		if (Victim != INDEX_NONE)
		{
			UE_LOG(LogTwinFleet, Log, TEXT("t=%.1f deadlock:%s -> %s"), GetSimTime(), *Members, *Outcome);
		}
		Emit(ETwinFleetEventKind::Deadlock, Victim, INDEX_NONE, FString::Printf(TEXT("deadlock:%s -> %s"), *Members, *Outcome));
		if (bMeasure)
		{
			Kpi.DeadlockReplans += Result == 1 ? 1 : 0;
			Kpi.DeadlockEvacuations += Result == 2 ? 1 : 0;
			Kpi.DeadlocksUnresolved += Result == 0 ? 1 : 0;
		}
		for (const int32 Id : Cycle)
		{
			Traffic.ResetWait(Id);
			Traffic.ClearBlocked(Id);
		}
	}

	// Idle robots in the way are moved; long waits outside a cycle are stalls.
	const double Confirm = Traffic.GetSettings().DeadlockConfirmSeconds;
	for (FTwinFleetRobot& Robot : Robots)
	{
		const FTwinTrafficRobot& State = Traffic.GetRobot(Robot.Id);
		if (State.BlockedBy.Num() == 0 || State.WaitSeconds < Confirm)
		{
			continue;
		}
		for (const int32 BlockerId : TArray<int32>(State.BlockedBy))
		{
			FTwinFleetRobot& Blocker = Robots[BlockerId];
			// Only robots idle for a while (one that just finished gets its next order at the next dispatch).
			if (Blocker.Activity != ETwinRobotActivity::Idle || Blocker.Follower.IsActive() || Blocker.IdleSeconds < Confirm)
			{
				continue;
			}
			const TSet<int32> Exclude = RemainingPathNodes({Robot.Id});
			bool bMoved = ReturnHome(Blocker, &Exclude);
			if (!bMoved)
			{
				TSet<int32> Blocked;
				const int32 Refuge = FindRefuge(Blocker, {Robot.Id}, Blocked);
				bMoved = Refuge != INDEX_NONE && NavigateTo(Blocker, Refuge, &Blocked);
				if (bMoved)
				{
					Blocker.Activity = ETwinRobotActivity::Return;
				}
			}
			if (bMoved && bMeasure)
			{
				++Kpi.Nudges;
			}
		}
		if (State.WaitSeconds >= Traffic.GetSettings().StallSeconds)
		{
			if (bMeasure)
			{
				++Kpi.Stalls;
			}
			const TArray<int32> Blockers = State.BlockedBy;
			const int32 Result = TryUnblock(Robot, Blockers);
			UE_LOG(LogTwinFleet, Log, TEXT("t=%.1f stall: %s at %s waited %.0f s for %d robot(s): %s"), GetSimTime(), *Robot.Name,
				*Layout.Nodes[Robot.Node].Id, State.WaitSeconds, Blockers.Num(), Result == 1 ? TEXT("replanned") : Result == 2 ? TEXT("evacuates") : TEXT("no way out"));
			Emit(ETwinFleetEventKind::Stall, Robot.Id, Robot.Order, FString::Printf(TEXT("%s stalled at %s for %.0f s: %s"), *Robot.Name,
				*Layout.Nodes[Robot.Node].Id, State.WaitSeconds, Result == 1 ? TEXT("replanned") : Result == 2 ? TEXT("evacuates") : TEXT("no way out")));
			Traffic.ResetWait(Robot.Id);
		}
	}
}

void FTwinFleetSim::ApplySafety(FTwinFleetRobot& Robot, bool bMeasure)
{
	FTwinSafetyMonitor& Monitor = Robot.Safety;
	const FTwinSafetyParams& Params = SafetyFields.GetParams();
	const FVector2D Position(Robot.State.X, Robot.State.Y);
	Monitor.TimeToScan -= StepSeconds;
	if (Monitor.TimeToScan <= 1e-9)
	{
		TRACE_CPUPROFILER_EVENT_SCOPE(TwinFleet_Scan);
		Monitor.TimeToScan += 1.0 / Params.Scanner.RateHz;
		Monitor.Band = SafetyFields.SelectBand(Robot.State.Speed, Robot.LastCommand.YawRate, Config.SafetyMode);
		TwinScan2D::Scan(Params.Scanner, Position, Robot.State.Yaw, Obstacles, SafetyFields.EvalRange(Monitor.Band), Robot.Id, Monitor.LastScan);
		Monitor.Evaluate(Monitor.LastScan, Position, Robot.State.Yaw, SafetyFields.GetField(Monitor.Band));
	}
	const ETwinSafetyState Before = Monitor.State;
	const double Cap = Monitor.Step(StepSeconds, Params);
	if (Monitor.State == ETwinSafetyState::Protective)
	{
		if (Before != ETwinSafetyState::Protective)
		{
			++Robot.ProtectiveStops;
			if (bMeasure)
			{
				++Kpi.ProtectiveStops;
				if (Monitor.Intruders.Num() > 0 && Monitor.Intruders.Last() >= WorkerIdBase)
				{
					++Kpi.ProtectiveStopsByWorkers;
				}
			}
			Emit(ETwinFleetEventKind::ProtectiveStop, Robot.Id, Robot.Order, FString::Printf(TEXT("%s protective stop at %s (%s)"), *Robot.Name,
				*Layout.Nodes[Robot.Node].Id, Monitor.Intruders.Num() > 0 ? *DescribeHit(Monitor.Intruders.Last()) : TEXT("unknown")));
		}
		Robot.ProtectiveSeconds += StepSeconds;
		if (bMeasure)
		{
			Kpi.ProtectiveSeconds += StepSeconds;
		}
		Robot.LastCommand = FTwinDiffDriveCommand();
	}
	else if (Monitor.State == ETwinSafetyState::Warning)
	{
		if (bMeasure)
		{
			Kpi.WarningSeconds += StepSeconds;
		}
		Robot.LastCommand.Speed = FMath::Clamp(Robot.LastCommand.Speed, -Cap, Cap);
	}
}

void FTwinFleetSim::CheckInterventions(bool bMeasure)
{
	TArray<int32> Stuck;
	for (FTwinFleetRobot& Robot : Robots)
	{
		if (Robot.Follower.IsActive() && Robot.Safety.ProtectiveSeconds >= Config.InterventionSeconds)
		{
			// Stopped only by workers: they walk on by themselves, nobody moves the robot.
			if (Robot.Safety.Intruders.Num() > 0 && Robot.Safety.Intruders[0] >= WorkerIdBase)
			{
				if (FMath::Fmod(Robot.Safety.ProtectiveSeconds, 60.0) < StepSeconds)
				{
					const FTwinWorker& Worker = Crowd.GetWorkers()[Robot.Safety.Intruders[0] - WorkerIdBase];
					UE_LOG(LogTwinFleet, Log, TEXT("t=%.1f standoff: %s (%s) at %s stopped %.0f s by worker %d at (%.2f, %.2f) %s, gap %.2f"), GetSimTime(), *Robot.Name,
						LexToString(Robot.Activity), *Layout.Nodes[Robot.Node].Id, Robot.Safety.ProtectiveSeconds, Worker.Id, Worker.Position.X, Worker.Position.Y,
						Worker.PauseLeft > 0.0 ? TEXT("pausing") : Worker.bWalking ? TEXT("walking") : TEXT("blocked"), WorkerGap(Worker, Robot));
				}
				continue;
			}
			Stuck.Add(Robot.Id);
		}
	}
	// The robot that yields first is moved; robots it was blocking get a fresh chance before they count as stuck.
	Stuck.Sort([this](int32 A, int32 B) { return Yields(Robots[A], Robots[B]); });
	for (const int32 Id : Stuck)
	{
		FTwinFleetRobot& Robot = Robots[Id];
		if (!Robot.Follower.IsActive() || Robot.Safety.ProtectiveSeconds < Config.InterventionSeconds)
		{
			continue;
		}
		Intervene(Robot, bMeasure);
		if (Robot.Activity == ETwinRobotActivity::Recover)
		{
			for (FTwinFleetRobot& Other : Robots)
			{
				if (Other.Safety.Intruders.Contains(Id))
				{
					Other.Safety.ProtectiveSeconds = 0.0;
				}
			}
		}
	}
}

void FTwinFleetSim::Intervene(FTwinFleetRobot& Robot, bool bMeasure)
{
	// An operator pushes the robot to the nearest node that is free (no robot close, reservable, off the way of the
	// robots in its field) and it waits out the intervention time there.
	TArray<int32> Intruders = Robot.Safety.Intruders;
	Intruders.RemoveAll([this](int32 Id) { return !Robots.IsValidIndex(Id); }); // workers have no path
	const TSet<int32> TheirWay = RemainingPathNodes(Intruders);
	const FTwinRobotSpec& Spec = GetRobotSpec(Robot.Id);
	const double Clearance = FMath::Sqrt(FMath::Square(Spec.Length) + FMath::Square(Spec.Width)) + 0.4;
	const FVector2D Position(Robot.State.X, Robot.State.Y);
	int32 Best = INDEX_NONE;
	double BestDistance = TNumericLimits<double>::Max();
	for (int32 Node = 0; Node < Graph.NumNodes(); ++Node)
	{
		const FVector2D Spot = Graph.GetPositions()[Node];
		const double Distance = FVector2D::Distance(Spot, Position);
		if (Distance >= BestDistance || Distance < 0.5 || TheirWay.Contains(Node) || IsClaimed(Node, Robot.Id) || !Traffic.CanPlace(Robot.Id, Node))
		{
			continue;
		}
		bool bFree = true;
		for (const FTwinFleetRobot& Other : Robots)
		{
			bFree &= Other.Id == Robot.Id || FVector2D::Distance(Spot, FVector2D(Other.State.X, Other.State.Y)) > Clearance;
		}
		if (bFree)
		{
			Best = Node;
			BestDistance = Distance;
		}
	}
	if (Best == INDEX_NONE)
	{
		Robot.Safety.ProtectiveSeconds = 0.0; // nowhere to put it now; try again later
		return;
	}
	++Robot.Interventions;
	if (bMeasure)
	{
		++Kpi.Interventions;
	}
	UE_LOG(LogTwinFleet, Log, TEXT("t=%.1f intervention: %s stuck near %s for %.0f s, moved to %s"), GetSimTime(), *Robot.Name,
		*Layout.Nodes[Robot.Node].Id, Robot.Safety.ProtectiveSeconds, *Layout.Nodes[Best].Id);
	Emit(ETwinFleetEventKind::Intervention, Robot.Id, Robot.Order, FString::Printf(TEXT("%s stuck near %s for %.0f s, operator moved it to %s"),
		*Robot.Name, *Layout.Nodes[Robot.Node].Id, Robot.Safety.ProtectiveSeconds, *Layout.Nodes[Best].Id));
	Robot.State.X = Graph.GetPositions()[Best].X;
	Robot.State.Y = Graph.GetPositions()[Best].Y;
	Robot.State.Speed = 0.0;
	Robot.State.YawRate = 0.0;
	Robot.Node = Best;
	Robot.GoalNode = INDEX_NONE;
	Robot.DetourNode = INDEX_NONE;
	Robot.PathNodes.Reset();
	Robot.Follower.Clear();
	Robot.Safety.Reset();
	if (Traffic.IsEnabled())
	{
		Traffic.ReleaseAllBut(Robot.Id, INDEX_NONE, FVector2D(Robot.State.X, Robot.State.Y));
		Traffic.Place(Robot.Id, Best);
		Traffic.ResetWait(Robot.Id);
	}
	Robot.Activity = ETwinRobotActivity::Recover;
	Robot.RecoverLeft = Config.InterventionPenaltySeconds;
}

void FTwinFleetSim::CountCollisions(bool bMeasure)
{
	const int32 Num = Robots.Num();
	for (int32 A = 0; A < Num; ++A)
	{
		const FTwinRobotSpec& SpecA = GetRobotSpec(A);
		for (int32 B = A + 1; B < Num; ++B)
		{
			const FTwinRobotSpec& SpecB = GetRobotSpec(B);
			const double Reach = 0.5 * FMath::Sqrt(FMath::Square(SpecA.Length) + FMath::Square(SpecA.Width))
				+ 0.5 * FMath::Sqrt(FMath::Square(SpecB.Length) + FMath::Square(SpecB.Width));
			const FTwinDiffDriveState& SA = Robots[A].State;
			const FTwinDiffDriveState& SB = Robots[B].State;
			const uint64 Key = (static_cast<uint64>(A) << 32) | static_cast<uint32>(B);
			const bool bNear = FMath::Abs(SA.X - SB.X) < Reach && FMath::Abs(SA.Y - SB.Y) < Reach;
			if (bMeasure)
			{
				Kpi.MinCenterDistance = FMath::Min(Kpi.MinCenterDistance, FVector2D::Distance(FVector2D(SA.X, SA.Y), FVector2D(SB.X, SB.Y)));
			}
			const bool bOverlap = bNear && Overlaps(Footprint(SA, SpecA.Length, SpecA.Width), Footprint(SB, SpecB.Length, SpecB.Width));
			if (bOverlap)
			{
				bool bAlready = false;
				Overlapping.Add(Key, &bAlready);
				if (!bAlready && bMeasure)
				{
					++Kpi.Collisions;
				}
				if (!bAlready)
				{
					Emit(ETwinFleetEventKind::Collision, A, Robots[A].Order, FString::Printf(TEXT("footprints of %s and %s overlap"), *Robots[A].Name, *Robots[B].Name));
				}
			}
			else
			{
				Overlapping.Remove(Key);
			}
		}
	}
}

void FTwinFleetSim::HashPoses()
{
	for (const FTwinFleetRobot& Robot : Robots)
	{
		HashInt(PoseHash, FMath::RoundToInt64(Robot.State.X * 1000.0));
		HashInt(PoseHash, FMath::RoundToInt64(Robot.State.Y * 1000.0));
		HashInt(PoseHash, FMath::RoundToInt64(Robot.State.Yaw * 1000.0));
	}
	for (const FTwinWorker& Worker : Crowd.GetWorkers())
	{
		HashInt(PoseHash, FMath::RoundToInt64(Worker.Position.X * 1000.0));
		HashInt(PoseHash, FMath::RoundToInt64(Worker.Position.Y * 1000.0));
	}
}

double FTwinFleetSim::WorkerGap(const FTwinWorker& Worker, const FTwinFleetRobot& Robot) const
{
	const FTwinRobotSpec& Spec = GetRobotSpec(Robot.Id);
	const double Cos = FMath::Cos(Robot.State.Yaw);
	const double Sin = FMath::Sin(Robot.State.Yaw);
	const FVector2D Rel = Worker.Position - FVector2D(Robot.State.X, Robot.State.Y);
	const double LX = FMath::Abs(Rel.X * Cos + Rel.Y * Sin) - 0.5 * Spec.Length;
	const double LY = FMath::Abs(-Rel.X * Sin + Rel.Y * Cos) - 0.5 * Spec.Width;
	const double Outside = FVector2D(FMath::Max(LX, 0.0), FMath::Max(LY, 0.0)).Size();
	const double Inside = FMath::Min(FMath::Max(LX, LY), 0.0);
	return Outside + Inside - Config.Workers.Radius;
}

void FTwinFleetSim::MeasureWorkers(bool bMeasure)
{
	for (const FTwinWorker& Worker : Crowd.GetWorkers())
	{
		for (const FTwinFleetRobot& Robot : Robots)
		{
			const double Gap = WorkerGap(Worker, Robot);
			const int64 Key = static_cast<int64>(Worker.Id) * 100000 + Robot.Id;
			if (bMeasure)
			{
				Kpi.MinWorkerGap = FMath::Min(Kpi.MinWorkerGap, Gap);
			}
			auto Track = [bMeasure, Key](TSet<int64>& Pairs, bool bInside, int32& Counter)
			{
				if (!bInside)
				{
					Pairs.Remove(Key);
					return;
				}
				bool bAlready = false;
				Pairs.Add(Key, &bAlready);
				if (!bAlready && bMeasure)
				{
					++Counter;
				}
			};
			const int32 ContactsBefore = Kpi.WorkerContacts;
			const bool bWasTouching = WorkerContactPairs.Contains(Key);
			Track(WorkerContactPairs, Gap <= 0.0, Kpi.WorkerContacts);
			if (!bWasTouching && Gap <= 0.0)
			{
				Emit(ETwinFleetEventKind::WorkerContact, Robot.Id, Robot.Order, FString::Printf(TEXT("worker %d touched %s (%s, %.2f m/s) near %s"),
					Worker.Id, *Robot.Name, LexToString(Robot.Activity), Robot.State.Speed, *Layout.Nodes[Robot.Node].Id));
			}
			if (Kpi.WorkerContacts != ContactsBefore)
			{
				UE_LOG(LogTwinFleet, Log, TEXT("t=%.1f worker contact: worker %d (%s) and %s (%s, v %.2f, w %.2f, safety %s, band %d) at node %s"),
					GetSimTime(), Worker.Id, Worker.bWalking ? TEXT("walking") : TEXT("standing"), *Robot.Name, LexToString(Robot.Activity),
					Robot.State.Speed, Robot.State.YawRate, LexToString(Robot.Safety.State), Robot.Safety.Band, *Layout.Nodes[Robot.Node].Id);
			}
			Track(WorkerClosePairs, Gap < 0.3, Kpi.WorkerCloseCalls);
		}
	}
}

FString FTwinFleetSim::TrajectoryHash() const
{
	return FString::Printf(TEXT("%016llx"), PoseHash);
}

void FTwinFleetSim::Emit(ETwinFleetEventKind Kind, int32 RobotId, int32 OrderIndex, FString Text)
{
	if (Events.Num() >= MaxEvents)
	{
		Events.RemoveAt(0, MaxEvents / 2, EAllowShrinking::No);
	}
	FTwinFleetEvent& Event = Events.AddDefaulted_GetRef();
	Event.Seq = NextEventSeq++;
	Event.Time = GetSimTime();
	Event.Kind = Kind;
	Event.Robot = RobotId;
	Event.Order = OrderIndex;
	Event.Text = MoveTemp(Text);
}

FString FTwinFleetSim::DescribeHit(int32 HitId) const
{
	if (HitId >= WorkerIdBase)
	{
		return FString::Printf(TEXT("worker %d"), HitId - WorkerIdBase);
	}
	if (Robots.IsValidIndex(HitId))
	{
		return Robots[HitId].Name;
	}
	return TEXT("wall/rack");
}

const TCHAR* LexToString(ETwinFleetEventKind Kind)
{
	switch (Kind)
	{
	case ETwinFleetEventKind::OrderQueued: return TEXT("order_queued");
	case ETwinFleetEventKind::OrderAssigned: return TEXT("order_assigned");
	case ETwinFleetEventKind::OrderDone: return TEXT("order_done");
	case ETwinFleetEventKind::OrderFailed: return TEXT("order_failed");
	case ETwinFleetEventKind::ProtectiveStop: return TEXT("protective_stop");
	case ETwinFleetEventKind::Intervention: return TEXT("intervention");
	case ETwinFleetEventKind::Deadlock: return TEXT("deadlock");
	case ETwinFleetEventKind::Stall: return TEXT("stall");
	case ETwinFleetEventKind::Collision: return TEXT("collision");
	case ETwinFleetEventKind::WorkerContact: return TEXT("worker_contact");
	case ETwinFleetEventKind::LineStarvation: return TEXT("line_starvation");
	case ETwinFleetEventKind::LowBattery: return TEXT("low_battery");
	case ETwinFleetEventKind::OperatorAction: return TEXT("operator_action");
	}
	return TEXT("unknown");
}

const TCHAR* LexToString(ETwinFleetSeverity Severity)
{
	switch (Severity)
	{
	case ETwinFleetSeverity::Info: return TEXT("info");
	case ETwinFleetSeverity::Warning: return TEXT("warning");
	case ETwinFleetSeverity::Alarm: return TEXT("alarm");
	}
	return TEXT("unknown");
}

ETwinFleetSeverity SeverityOf(ETwinFleetEventKind Kind)
{
	switch (Kind)
	{
	case ETwinFleetEventKind::OrderFailed:
	case ETwinFleetEventKind::Intervention:
	case ETwinFleetEventKind::Collision:
	case ETwinFleetEventKind::WorkerContact:
	case ETwinFleetEventKind::LineStarvation:
		return ETwinFleetSeverity::Alarm;
	case ETwinFleetEventKind::ProtectiveStop:
	case ETwinFleetEventKind::Deadlock:
	case ETwinFleetEventKind::Stall:
	case ETwinFleetEventKind::LowBattery:
		return ETwinFleetSeverity::Warning;
	default:
		return ETwinFleetSeverity::Info;
	}
}

FString FTwinFleetSim::KpiJson() const
{
	const double Hours = Kpi.MeasuredSeconds / 3600.0;
	const int32 Num = Robots.Num();
	auto Round = [](double Value, double Scale = 1000.0) { return FMath::RoundToDouble(Value * Scale) / Scale; };

	TSharedRef<FJsonObject> Root = MakeShared<FJsonObject>();
	Root->SetStringField(TEXT("format"), TEXT("amrtwin-kpi"));
	Root->SetNumberField(TEXT("format_version"), 1);
	Root->SetStringField(TEXT("scenario"), Config.ScenarioId);
	Root->SetStringField(TEXT("layout"), Layout.Id);
	Root->SetStringField(TEXT("robot"), RobotSpec.Id);
	Root->SetNumberField(TEXT("robots"), Num);
	Root->SetStringField(TEXT("nav_mode"), LexToString(Config.NavMode));
	Root->SetStringField(TEXT("charge_policy"), LexToString(Config.ChargePolicy));
	Root->SetStringField(TEXT("dispatch_policy"), LexToString(Config.DispatchPolicy));
	Root->SetStringField(TEXT("traffic"), Traffic.IsEnabled() ? TEXT("on") : TEXT("off"));
	Root->SetNumberField(TEXT("lookahead_nodes"), Config.Traffic.LookaheadNodes);
	Root->SetNumberField(TEXT("seed"), Config.Seed);
	Root->SetNumberField(TEXT("saturate_queue"), Config.SaturateQueue);
	Root->SetNumberField(TEXT("sim_seconds"), Round(GetSimTime()));
	Root->SetNumberField(TEXT("warmup_seconds"), Config.WarmupSeconds);
	Root->SetNumberField(TEXT("measured_seconds"), Round(Kpi.MeasuredSeconds));

	TSharedRef<FJsonObject> OrdersObject = MakeShared<FJsonObject>();
	OrdersObject->SetNumberField(TEXT("created"), Kpi.OrdersCreated);
	OrdersObject->SetNumberField(TEXT("done"), Kpi.OrdersDone);
	OrdersObject->SetNumberField(TEXT("failed"), Kpi.OrdersFailed);
	OrdersObject->SetNumberField(TEXT("queued_at_end"), Queue.Num());
	OrdersObject->SetNumberField(TEXT("throughput_per_hour"), Hours > 0.0 ? Round(Kpi.OrdersDone / Hours, 100.0) : 0.0);
	OrdersObject->SetNumberField(TEXT("throughput_per_robot_hour"), Hours > 0.0 && Num > 0 ? Round(Kpi.OrdersDone / Hours / Num, 100.0) : 0.0);
	OrdersObject->SetNumberField(TEXT("mean_cycle_s"), Kpi.OrdersDone > 0 ? Round(Kpi.CycleSecondsSum / Kpi.OrdersDone, 100.0) : 0.0);
	OrdersObject->SetNumberField(TEXT("mean_queue_s"), Kpi.OrdersDone > 0 ? Round(Kpi.QueueSecondsSum / Kpi.OrdersDone, 100.0) : 0.0);
	Root->SetObjectField(TEXT("orders"), OrdersObject);

	TSharedRef<FJsonObject> TrafficObject = MakeShared<FJsonObject>();
	TrafficObject->SetNumberField(TEXT("wait_s"), Round(Kpi.TrafficWaitSeconds, 10.0));
	TrafficObject->SetNumberField(TEXT("wait_s_per_hour"), Hours > 0.0 ? Round(Kpi.TrafficWaitSeconds / Hours, 10.0) : 0.0);
	TrafficObject->SetNumberField(TEXT("wait_fraction"), Hours > 0.0 && Num > 0 ? Round(Kpi.TrafficWaitSeconds / (Kpi.MeasuredSeconds * Num), 10000.0) : 0.0);
	TrafficObject->SetNumberField(TEXT("deadlocks"), Kpi.Deadlocks);
	TrafficObject->SetNumberField(TEXT("deadlock_replans"), Kpi.DeadlockReplans);
	TrafficObject->SetNumberField(TEXT("deadlock_evacuations"), Kpi.DeadlockEvacuations);
	TrafficObject->SetNumberField(TEXT("deadlocks_unresolved"), Kpi.DeadlocksUnresolved);
	TrafficObject->SetNumberField(TEXT("stalls"), Kpi.Stalls);
	TrafficObject->SetNumberField(TEXT("nudges"), Kpi.Nudges);
	TrafficObject->SetNumberField(TEXT("collisions"), Kpi.Collisions);
	TrafficObject->SetNumberField(TEXT("local_avoidance_s"), Round(Kpi.LocalAvoidanceSeconds, 10.0));
	TrafficObject->SetNumberField(TEXT("local_detours"), Kpi.LocalDetours);
	TrafficObject->SetNumberField(TEXT("dynamic_reroutes"), Kpi.DynamicReroutes);
	Root->SetObjectField(TEXT("traffic_control"), TrafficObject);

	// utilization: share of robot time with an order; productive: with an order and not stopped by traffic control.
	Root->SetNumberField(TEXT("utilization"), Hours > 0.0 && Num > 0 ? Round(Kpi.BusySeconds / (Kpi.MeasuredSeconds * Num), 10000.0) : 0.0);
	const double Lost = Kpi.TrafficWaitSeconds + Kpi.ProtectiveSeconds + Kpi.RecoverSeconds;
	Root->SetNumberField(TEXT("productive_fraction"), Hours > 0.0 && Num > 0 ? Round((Kpi.BusySeconds - Lost) / (Kpi.MeasuredSeconds * Num), 10000.0) : 0.0);

	TSharedRef<FJsonObject> SafetyObject = MakeShared<FJsonObject>();
	SafetyObject->SetStringField(TEXT("mode"), LexToString(Config.SafetyMode));
	SafetyObject->SetNumberField(TEXT("protective_stops"), Kpi.ProtectiveStops);
	SafetyObject->SetNumberField(TEXT("protective_stops_per_hour"), Hours > 0.0 ? Round(Kpi.ProtectiveStops / Hours, 10.0) : 0.0);
	SafetyObject->SetNumberField(TEXT("protective_s"), Round(Kpi.ProtectiveSeconds, 10.0));
	SafetyObject->SetNumberField(TEXT("warning_fraction"), Hours > 0.0 && Num > 0 ? Round(Kpi.WarningSeconds / (Kpi.MeasuredSeconds * Num), 10000.0) : 0.0);
	SafetyObject->SetNumberField(TEXT("interventions"), Kpi.Interventions);
	SafetyObject->SetNumberField(TEXT("interventions_per_hour"), Hours > 0.0 ? Round(Kpi.Interventions / Hours, 100.0) : 0.0);
	SafetyObject->SetNumberField(TEXT("recover_s"), Round(Kpi.RecoverSeconds, 10.0));
	SafetyObject->SetNumberField(TEXT("min_center_distance_m"), Kpi.MinCenterDistance < 1e30 ? Round(Kpi.MinCenterDistance) : -1.0);
	Root->SetObjectField(TEXT("safety"), SafetyObject);

	TSharedRef<FJsonObject> WorkersObject = MakeShared<FJsonObject>();
	WorkersObject->SetNumberField(TEXT("count"), Crowd.Num());
	WorkersObject->SetNumberField(TEXT("protective_stops"), Kpi.ProtectiveStopsByWorkers);
	WorkersObject->SetNumberField(TEXT("protective_stops_per_hour"), Hours > 0.0 ? Round(Kpi.ProtectiveStopsByWorkers / Hours, 10.0) : 0.0);
	WorkersObject->SetNumberField(TEXT("contacts"), Kpi.WorkerContacts);
	WorkersObject->SetNumberField(TEXT("close_calls"), Kpi.WorkerCloseCalls);
	WorkersObject->SetNumberField(TEXT("close_calls_per_hour"), Hours > 0.0 ? Round(Kpi.WorkerCloseCalls / Hours, 10.0) : 0.0);
	WorkersObject->SetNumberField(TEXT("min_gap_m"), Kpi.MinWorkerGap < 1e30 ? Round(Kpi.MinWorkerGap) : -1.0);
	Root->SetObjectField(TEXT("workers"), WorkersObject);

	double SocSum = 0.0;
	for (const FTwinFleetRobot& Robot : Robots)
	{
		SocSum += Robot.BatterySoc;
	}
	TSharedRef<FJsonObject> BatteryObject = MakeShared<FJsonObject>();
	BatteryObject->SetNumberField(TEXT("charging_s"), Round(Kpi.ChargingSeconds, 10.0));
	BatteryObject->SetNumberField(TEXT("low_battery_events"), Kpi.LowBatteryEvents);
	BatteryObject->SetNumberField(TEXT("mean_soc"), Num > 0 ? Round(SocSum / Num, 1000.0) : 1.0);
	Root->SetObjectField(TEXT("battery"), BatteryObject);

	TSharedRef<FJsonObject> FactoryObject = MakeShared<FJsonObject>();
	FactoryObject->SetNumberField(TEXT("cells"), Cells.Num());
	FactoryObject->SetNumberField(TEXT("doors"), Doors.Num());
	FactoryObject->SetNumberField(TEXT("line_starvation_s"), Round(Kpi.LineStarvationSeconds, 10.0));
	FactoryObject->SetNumberField(TEXT("line_starvation_events"), Kpi.LineStarvationEvents);
	FactoryObject->SetNumberField(TEXT("door_wait_s"), Round(Kpi.DoorWaitSeconds, 10.0));
	Root->SetObjectField(TEXT("factory"), FactoryObject);

	Root->SetNumberField(TEXT("driven_m"), Round(Kpi.DrivenMeters, 10.0));

	TArray<TSharedPtr<FJsonValue>> PerRobot;
	for (const FTwinFleetRobot& Robot : Robots)
	{
		const FTwinRobotSpec& Spec = GetRobotSpec(Robot.Id);
		TSharedRef<FJsonObject> Entry = MakeShared<FJsonObject>();
		Entry->SetStringField(TEXT("name"), Robot.Name);
		Entry->SetStringField(TEXT("spec"), Spec.Id);
		Entry->SetStringField(TEXT("capability"), Spec.Capability);
		Entry->SetNumberField(TEXT("soc"), Round(Robot.BatterySoc, 1000.0));
		Entry->SetBoolField(TEXT("carrying"), Robot.bCarryingPayload);
		Entry->SetNumberField(TEXT("orders_done"), Robot.OrdersDone);
		Entry->SetNumberField(TEXT("driven_m"), Round(Robot.DrivenDistance, 10.0));
		Entry->SetNumberField(TEXT("wait_s"), Round(Robot.WaitSeconds, 10.0));
		Entry->SetNumberField(TEXT("busy_s"), Round(Robot.BusySeconds, 10.0));
		Entry->SetNumberField(TEXT("charging_s"), Round(Robot.ChargingSeconds, 10.0));
		Entry->SetNumberField(TEXT("local_detours"), Robot.LocalDetours);
		Entry->SetNumberField(TEXT("dynamic_reroutes"), Robot.DynamicReroutes);
		Entry->SetNumberField(TEXT("deadlocks"), Robot.Deadlocks);
		Entry->SetNumberField(TEXT("protective_stops"), Robot.ProtectiveStops);
		Entry->SetNumberField(TEXT("interventions"), Robot.Interventions);
		PerRobot.Add(MakeShared<FJsonValueObject>(Entry));
	}
	Root->SetArrayField(TEXT("per_robot"), PerRobot);

	TSharedRef<FJsonObject> NodeWait = MakeShared<FJsonObject>();
	for (int32 Node = 0; Node < Kpi.NodeWaitSeconds.Num(); ++Node)
	{
		if (Kpi.NodeWaitSeconds[Node] > 0.0)
		{
			NodeWait->SetNumberField(Layout.Nodes[Node].Id, Round(Kpi.NodeWaitSeconds[Node], 10.0));
		}
	}
	Root->SetObjectField(TEXT("node_wait_s"), NodeWait);
	Root->SetStringField(TEXT("trajectory_hash"), TrajectoryHash());

	FString Text;
	const TSharedRef<TJsonWriter<TCHAR, TPrettyJsonPrintPolicy<TCHAR>>> Writer = TJsonWriterFactory<TCHAR, TPrettyJsonPrintPolicy<TCHAR>>::Create(&Text);
	FJsonSerializer::Serialize(Root, Writer);
	return Text;
}

void FTwinFleetSim::StepDoors()
{
	for (FTwinDoorRuntime& Door : Doors)
	{
		bool bRequestOpen = false;
		for (const FTwinFleetRobot& Robot : Robots)
		{
			if (FVector2D::Distance(FVector2D(Robot.State.X, Robot.State.Y), Door.Center) <= 5.5)
			{
				bRequestOpen = true;
				break;
			}
		}
		const double Rate = 1.0 / FMath::Max(Door.OpenSeconds, 0.1);
		if (bRequestOpen)
		{
			Door.HoldLeft = Door.HoldSeconds;
			if (Door.State == ETwinDoorState::Closed || Door.State == ETwinDoorState::Closing)
			{
				Door.State = ETwinDoorState::Opening;
			}
			if (Door.State == ETwinDoorState::Opening)
			{
				Door.Progress = FMath::Min(1.0, Door.Progress + Rate * StepSeconds);
				if (Door.Progress >= 1.0 - 1e-6)
				{
					Door.Progress = 1.0;
					Door.State = ETwinDoorState::Open;
				}
			}
		}
		else
		{
			if (Door.State == ETwinDoorState::Open)
			{
				Door.HoldLeft -= StepSeconds;
				if (Door.HoldLeft <= 0.0)
				{
					Door.State = ETwinDoorState::Closing;
				}
			}
			else if (Door.State == ETwinDoorState::Opening)
			{
				Door.State = ETwinDoorState::Closing;
			}
			if (Door.State == ETwinDoorState::Closing)
			{
				Door.Progress = FMath::Max(0.0, Door.Progress - Rate * StepSeconds);
				if (Door.Progress <= 1e-6)
				{
					Door.Progress = 0.0;
					Door.State = ETwinDoorState::Closed;
				}
			}
		}
	}
}

bool FTwinFleetSim::IsDoorBlocked(const FTwinFleetRobot& Robot) const
{
	if (!Robot.Follower.IsActive() || Robot.Follower.GetMode() != ETwinFollowerMode::Drive)
	{
		return false;
	}
	const FVector2D Pos(Robot.State.X, Robot.State.Y);
	const FVector2D Forward(FMath::Cos(Robot.State.Yaw), FMath::Sin(Robot.State.Yaw));
	for (const FTwinDoorRuntime& Door : Doors)
	{
		if (Door.State == ETwinDoorState::Open)
		{
			continue;
		}
		const FVector2D ToDoor = Door.Center - Pos;
		const double Dist = ToDoor.Size();
		if (Dist < 2.2 && Dist > 0.15 && FVector2D::DotProduct(ToDoor / Dist, Forward) > 0.35)
		{
			return true;
		}
	}
	return false;
}

void FTwinFleetSim::StepCells(bool bMeasure)
{
	for (FTwinCellRuntime& Cell : Cells)
	{
		Cell.ConsumeTimer -= StepSeconds;
		if (Cell.ConsumeTimer <= 0.0)
		{
			Cell.ConsumeTimer += Cell.ConsumePeriodSeconds;
			if (Cell.Buffer > 0)
			{
				--Cell.Buffer;
			}
		}
		const bool bNowStarving = (Cell.Buffer == 0);
		if (bNowStarving)
		{
			if (!Cell.bStarving)
			{
				Cell.bStarving = true;
				if (bMeasure)
				{
					++Kpi.LineStarvationEvents;
				}
				Emit(ETwinFleetEventKind::LineStarvation, INDEX_NONE, INDEX_NONE,
					FString::Printf(TEXT("%s (%s) buffer empty -> LINE STARVATION"), *Cell.Id, *Cell.Kind));
			}
			Cell.StarveSeconds += StepSeconds;
			if (bMeasure)
			{
				Kpi.LineStarvationSeconds += StepSeconds;
			}
		}
		else
		{
			Cell.bStarving = false;
		}
	}
}

void FTwinFleetSim::OnCellDelivery(int32 NodeIndex)
{
	for (FTwinCellRuntime& Cell : Cells)
	{
		if (Cell.InputNode == NodeIndex)
		{
			Cell.Buffer = FMath::Min(Cell.Capacity, Cell.Buffer + 2);
			Cell.bReplenishQueued = (Cell.Buffer <= Cell.LowThreshold);
			Cell.bStarving = false;
		}
	}
}

int32 FTwinFleetSim::ReserveFreeCharger(int32 RobotId)
{
	for (const TPair<int32, int32>& Pair : ChargerOwners)
	{
		if (Pair.Value == RobotId)
		{
			return Pair.Key;
		}
	}
	const FVector2D Pos(Robots[RobotId].State.X, Robots[RobotId].State.Y);
	int32 Best = INDEX_NONE;
	double BestDist = TNumericLimits<double>::Max();
	for (const int32 ChargerNode : ChargerNodes)
	{
		if (ChargerOwners.Contains(ChargerNode) || IsClaimed(ChargerNode, RobotId))
		{
			continue;
		}
		const double Dist = FVector2D::Distance(Pos, Graph.GetPositions()[ChargerNode]);
		if (Dist < BestDist)
		{
			BestDist = Dist;
			Best = ChargerNode;
		}
	}
	if (Best != INDEX_NONE)
	{
		ChargerOwners.Add(Best, RobotId);
		Robots[RobotId].ChargerNode = Best;
	}
	return Best;
}

void FTwinFleetSim::ReleaseCharger(int32 RobotId)
{
	if (Robots.IsValidIndex(RobotId) && Robots[RobotId].ChargerNode != INDEX_NONE)
	{
		if (const int32* Owner = ChargerOwners.Find(Robots[RobotId].ChargerNode))
		{
			if (*Owner == RobotId)
			{
				ChargerOwners.Remove(Robots[RobotId].ChargerNode);
			}
		}
		Robots[RobotId].ChargerNode = INDEX_NONE;
	}
}

void FTwinFleetSim::StepBattery(FTwinFleetRobot& Robot, bool bMeasure)
{
	if (Config.ChargePolicy == ETwinChargePolicy::Off)
	{
		Robot.BatterySoc = 1.0;
		return;
	}
	const FTwinRobotSpec& Spec = GetRobotSpec(Robot.Id);
	int32 ChargingCount = 0;
	for (const FTwinFleetRobot& R : Robots)
	{
		if (R.Activity == ETwinRobotActivity::Charge || R.bGoingToCharge)
		{
			++ChargingCount;
		}
	}
	const int32 MaxOppChargers = FMath::Min(ChargerNodes.Num(), FMath::Max(1, Robots.Num() / 3));

	const double BeforeSoc = Robot.BatterySoc;
	if (Robot.Activity == ETwinRobotActivity::Charge)
	{
		const double GainWh = Spec.Battery.ChargePowerW * Config.BatteryDrainScale * (StepSeconds / 3600.0);
		Robot.BatterySoc = FMath::Min(1.0, Robot.BatterySoc + GainWh / FMath::Max(Spec.Battery.CapacityWh, 1.0));
		Robot.ChargingSeconds += StepSeconds;
		if (bMeasure)
		{
			Kpi.ChargingSeconds += StepSeconds;
		}
		const double TargetSoc = (Config.ChargePolicy == ETwinChargePolicy::Opportunity)
			? FMath::Min(Spec.Battery.ResumeSoc, 0.78)
			: Spec.Battery.ResumeSoc;
		if (Robot.BatterySoc >= TargetSoc)
		{
			ReleaseCharger(Robot.Id);
			Robot.Activity = ETwinRobotActivity::Idle;
			Robot.IdleSeconds = 0.0;
		}
		return;
	}

	const double SpeedFrac = FMath::Clamp(FMath::Abs(Robot.State.Speed) / FMath::Max(Spec.Dynamics.MaxSpeed, 0.1), 0.0, 1.0);
	const double MovePower = SpeedFrac * (Robot.bCarryingPayload ? Spec.Battery.DrainLoadedW : Spec.Battery.DrainDriveW);
	const double PowerW = Spec.Battery.DrainIdleW + MovePower;
	const double DrainWh = PowerW * Config.BatteryDrainScale * (StepSeconds / 3600.0);
	Robot.BatterySoc = FMath::Max(0.02, Robot.BatterySoc - DrainWh / FMath::Max(Spec.Battery.CapacityWh, 1.0));

	if (BeforeSoc > Spec.Battery.CriticalSoc && Robot.BatterySoc <= Spec.Battery.CriticalSoc)
	{
		++Robot.LowBatteryEvents;
		if (bMeasure)
		{
			++Kpi.LowBatteryEvents;
		}
		Emit(ETwinFleetEventKind::LowBattery, Robot.Id, Robot.Order,
			FString::Printf(TEXT("%s SoC %.0f%% <= critical %.0f%%"), *Robot.Name, Robot.BatterySoc * 100.0, Spec.Battery.CriticalSoc * 100.0));
	}

	if (Robot.bPaused || Robot.bFaulted || Robot.bGoingToCharge || Robot.Follower.IsActive())
	{
		return;
	}

	const bool bAtCharger = ChargerNodes.Contains(Robot.Node);
	if (bAtCharger && Robot.BatterySoc < Spec.Battery.ResumeSoc)
	{
		if (ChargerOwners.FindRef(Robot.Node) == Robot.Id || !ChargerOwners.Contains(Robot.Node))
		{
			ChargerOwners.Add(Robot.Node, Robot.Id);
			Robot.ChargerNode = Robot.Node;
			Robot.Activity = ETwinRobotActivity::Charge;
			return;
		}
	}

	const bool bNeedCritical = (Robot.BatterySoc <= Spec.Battery.CriticalSoc);
	const bool bNeedOpportunity = (Config.ChargePolicy == ETwinChargePolicy::Opportunity
		&& !Robot.bCarryingPayload
		&& Robot.BatterySoc < Spec.Battery.OpportunitySoc
		&& ChargerOwners.Num() < ChargerNodes.Num()
		&& ChargingCount < MaxOppChargers);
	if ((bNeedCritical || bNeedOpportunity) && (Robot.Activity == ETwinRobotActivity::Idle || Robot.Activity == ETwinRobotActivity::Return))
	{
		SendRobotToCharge(Robot.Id);
	}
}

TSet<int32> FTwinFleetSim::DynamicBlockedEdges() const
{
	TSet<int32> Blocked;
	if (ActiveMaintenanceZones.Num() == 0)
	{
		return Blocked;
	}
	for (int32 EdgeIdx = 0; EdgeIdx < Layout.Edges.Num(); ++EdgeIdx)
	{
		const FTwinLayoutEdge& Edge = Layout.Edges[EdgeIdx];
		const FVector2D A = Graph.GetPositions()[Edge.A];
		const FVector2D B = Graph.GetPositions()[Edge.B];
		const FVector2D Mid = (A + B) * 0.5;
		bool bBlocked = false;
		for (const FString& ZoneId : ActiveMaintenanceZones)
		{
			for (const FTwinLayoutSector& Sector : Layout.Sectors)
			{
				if (Sector.Id == ZoneId && (Sector.Contains(A) || Sector.Contains(B) || Sector.Contains(Mid)))
				{
					bBlocked = true;
					break;
				}
			}
			if (!bBlocked && ZoneId.StartsWith(TEXT("maint"), ESearchCase::IgnoreCase))
			{
				// Fallback spatial maintenance zone on northern plaza bypass if no named sector matches.
				const FVector2D ZoneCenter(0.0, 6.0);
				if (PointSegmentDistSq(ZoneCenter, A, B) < 4.5 * 4.5)
				{
					bBlocked = true;
				}
			}
			if (bBlocked)
			{
				break;
			}
		}
		if (bBlocked)
		{
			Blocked.Add(EdgeIdx);
		}
	}
	return Blocked;
}

bool FTwinFleetSim::SetRobotPaused(int32 RobotId, bool bInPaused)
{
	if (!Robots.IsValidIndex(RobotId))
	{
		return false;
	}
	FTwinFleetRobot& Robot = Robots[RobotId];
	Robot.bPaused = bInPaused;
	if (bInPaused)
	{
		Robot.LastCommand = FTwinDiffDriveCommand();
		if (!Robot.Follower.IsActive())
		{
			Robot.Activity = ETwinRobotActivity::Paused;
		}
	}
	else if (Robot.Activity == ETwinRobotActivity::Paused)
	{
		Robot.Activity = ETwinRobotActivity::Idle;
		Robot.IdleSeconds = 0.0;
	}
	Emit(ETwinFleetEventKind::OperatorAction, RobotId, Robot.Order,
		FString::Printf(TEXT("Operator %s %s"), bInPaused ? TEXT("paused") : TEXT("resumed"), *Robot.Name));
	return true;
}

bool FTwinFleetSim::SendRobotToCharge(int32 RobotId)
{
	if (!Robots.IsValidIndex(RobotId))
	{
		return false;
	}
	FTwinFleetRobot& Robot = Robots[RobotId];
	if (Robot.Order != INDEX_NONE)
	{
		CancelRobotOrder(RobotId);
	}
	const int32 ChargerNode = ReserveFreeCharger(RobotId);
	if (ChargerNode == INDEX_NONE)
	{
		return false;
	}
	if (Robot.Node == ChargerNode)
	{
		Robot.bGoingToCharge = false;
		Robot.Activity = ETwinRobotActivity::Charge;
		Emit(ETwinFleetEventKind::OperatorAction, RobotId, INDEX_NONE, FString::Printf(TEXT("%s docked to charge at %s"), *Robot.Name, *Layout.Nodes[ChargerNode].Id));
		return true;
	}
	if (NavigateTo(Robot, ChargerNode))
	{
		Robot.bGoingToCharge = true;
		Robot.Activity = ETwinRobotActivity::Return;
		Emit(ETwinFleetEventKind::OperatorAction, RobotId, INDEX_NONE, FString::Printf(TEXT("%s dispatched to charger %s"), *Robot.Name, *Layout.Nodes[ChargerNode].Id));
		return true;
	}
	ReleaseCharger(RobotId);
	return false;
}

bool FTwinFleetSim::CancelRobotOrder(int32 RobotId)
{
	if (!Robots.IsValidIndex(RobotId))
	{
		return false;
	}
	FTwinFleetRobot& Robot = Robots[RobotId];
	if (Robot.Order == INDEX_NONE)
	{
		return false;
	}
	Robot.Follower.Clear();
	Robot.GoalNode = INDEX_NONE;
	Robot.PathNodes.Reset();
	if (Traffic.IsEnabled())
	{
		Traffic.ReleaseAllBut(Robot.Id, Robot.Node, FVector2D(Robot.State.X, Robot.State.Y));
	}
	FailOrder(Robot, TEXT("cancelled by operator"));
	Emit(ETwinFleetEventKind::OperatorAction, RobotId, INDEX_NONE, FString::Printf(TEXT("Operator cancelled order on %s"), *Robot.Name));
	return true;
}

bool FTwinFleetSim::SetRobotFault(int32 RobotId, bool bFault)
{
	if (!Robots.IsValidIndex(RobotId))
	{
		return false;
	}
	FTwinFleetRobot& Robot = Robots[RobotId];
	Robot.bFaulted = bFault;
	if (bFault)
	{
		Robot.LastCommand = FTwinDiffDriveCommand();
		if (Robot.Order != INDEX_NONE)
		{
			CancelRobotOrder(RobotId);
		}
		Robot.Activity = ETwinRobotActivity::Fault;
	}
	else if (Robot.Activity == ETwinRobotActivity::Fault)
	{
		Robot.Activity = Robot.bPaused ? ETwinRobotActivity::Paused : ETwinRobotActivity::Idle;
		Robot.IdleSeconds = 0.0;
	}
	Emit(ETwinFleetEventKind::OperatorAction, RobotId, Robot.Order,
		FString::Printf(TEXT("%s fault %s"), *Robot.Name, bFault ? TEXT("INJECTED") : TEXT("CLEARED")));
	return true;
}

bool FTwinFleetSim::SetDynamicObstacleActive(const FString& ObstacleId, bool bActive)
{
	DynamicObstacleOverrides.Add(ObstacleId, bActive);
	BuildDynamicStaticObstacles();
	Emit(ETwinFleetEventKind::OperatorAction, INDEX_NONE, INDEX_NONE,
		FString::Printf(TEXT("Obstacle '%s' %s"), *ObstacleId, bActive ? TEXT("ACTIVATED") : TEXT("CLEARED")));
	return true;
}

bool FTwinFleetSim::SetMaintenanceZoneActive(const FString& ZoneId, bool bActive)
{
	if (bActive)
	{
		ActiveMaintenanceZones.Add(ZoneId);
		const TSet<int32> Blocked = DynamicBlockedEdges();
		for (FTwinFleetRobot& Robot : Robots)
		{
			if (Robot.Follower.IsActive() && Robot.GoalNode != INDEX_NONE)
			{
				TryDynamicReroute(Robot);
			}
		}
	}
	else
	{
		ActiveMaintenanceZones.Remove(ZoneId);
	}
	Emit(ETwinFleetEventKind::OperatorAction, INDEX_NONE, INDEX_NONE,
		FString::Printf(TEXT("Maintenance zone '%s' %s"), *ZoneId, bActive ? TEXT("CLOSED") : TEXT("REOPENED")));
	return true;
}

bool FTwinFleetSim::SubmitUrgentCellJit(const FString& CellId)
{
	if (!bReady || PickupNodes.Num() == 0)
	{
		return false;
	}
	int32 TargetInput = INDEX_NONE;
	FString ResolvedId = CellId;
	for (const FTwinCellRuntime& Cell : Cells)
	{
		if ((CellId.IsEmpty() || Cell.Id == CellId) && Cell.InputNode != INDEX_NONE)
		{
			TargetInput = Cell.InputNode;
			ResolvedId = Cell.Id;
			break;
		}
	}
	if (TargetInput == INDEX_NONE && StationNodes.Num() > 0)
	{
		TargetInput = StationNodes[0];
		ResolvedId = Layout.Nodes[TargetInput].Id;
	}
	if (TargetInput == INDEX_NONE)
	{
		return false;
	}
	const int32 From = PickupNodes[Random.RandRange(0, PickupNodes.Num() - 1)];
	static const FTwinMacro Transport = FTwinMacro::Transport();
	TArray<FTwinTask> Tasks;
	FString Error;
	if (!Transport.Expand({{TEXT("from"), From}, {TEXT("to"), TargetInput}}, Tasks, Error))
	{
		return false;
	}
	const int32 OrderIdx = SubmitOrder(FString::Printf(TEXT("urgent_%s_%04d"), *ResolvedId, Orders.Num() + 1), MoveTemp(Tasks), 5, TEXT("urgent_jit"));
	Emit(ETwinFleetEventKind::OperatorAction, INDEX_NONE, OrderIdx,
		FString::Printf(TEXT("Urgent JIT dispatched -> %s"), *ResolvedId));
	return true;
}
