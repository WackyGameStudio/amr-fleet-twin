#pragma once

#include "CoreMinimal.h"
#include "Math/RandomStream.h"
#include "TwinFleetGraph.h"
#include "TwinFleetOrders.h"
#include "TwinFleetRobot.h"
#include "TwinFleetWorkers.h"
#include "TwinLayout.h"
#include "TwinLocalAvoidance.h"
#include "TwinSafetyField.h"
#include "TwinScan2D.h"
#include "TwinTrafficController.h"

enum class ETwinNavMode : uint8
{
	/** v1 deterministic corridor/node rail follower with stop-at-corner and safety-stop only. */
	Rail,
	/** v2 hybrid AMR navigation: strict corridors + smooth corners + ORCA/local detour + dynamic rerouting. */
	HybridAmr
};

enum class ETwinChargePolicy : uint8
{
	/** Battery simulation disabled (v1 compatibility). */
	Off,
	/** Charge only when SoC drops below CriticalSoc. */
	CriticalOnly,
	/** Charge when idle below OpportunitySoc, or force charge below CriticalSoc. */
	Opportunity
};

enum class ETwinDispatchPolicy : uint8
{
	/** v1 priority -> FIFO closest A* idle robot. */
	Greedy,
	/** v2 multi-criteria ACS: ETA + route congestion - order aging + battery margin + capability affinity. */
	SmartFms
};

enum class ETwinDoorState : uint8
{
	Closed,
	Opening,
	Open,
	Closing
};

struct TWINFLEET_API FTwinDoorRuntime
{
	FString Id;
	int32 Node = INDEX_NONE;
	FVector2D Center = FVector2D::ZeroVector;
	FVector2D Size = FVector2D(0.35, 3.6);
	double OpenSeconds = 1.2;
	double HoldSeconds = 3.5;
	ETwinDoorState State = ETwinDoorState::Closed;
	/** 0.0 = fully closed, 1.0 = fully open. */
	double Progress = 0.0;
	double HoldLeft = 0.0;
};

struct TWINFLEET_API FTwinCellRuntime
{
	FString Id;
	FString Kind;
	int32 InputNode = INDEX_NONE;
	int32 OutputNode = INDEX_NONE;
	int32 Capacity = 6;
	int32 Buffer = 4;
	int32 LowThreshold = 2;
	double ConsumePeriodSeconds = 45.0;
	double ConsumeTimer = 45.0;
	bool bReplenishQueued = false;
	bool bStarving = false;
	double StarveSeconds = 0.0;
};

TWINFLEET_API const TCHAR* LexToString(ETwinNavMode Mode);
TWINFLEET_API bool ParseNavMode(const FString& Text, ETwinNavMode& Out);
TWINFLEET_API const TCHAR* LexToString(ETwinChargePolicy Policy);
TWINFLEET_API bool ParseChargePolicy(const FString& Text, ETwinChargePolicy& Out);
TWINFLEET_API const TCHAR* LexToString(ETwinDispatchPolicy Policy);
TWINFLEET_API bool ParseDispatchPolicy(const FString& Text, ETwinDispatchPolicy& Out);

struct TWINFLEET_API FTwinFleetConfig
{
	FTwinTrafficSettings Traffic;
	/** Default load time at a pickup (s). */
	double PickSeconds = 4.0;
	/** Default unload time outside stations (s); stations use their transfer time. */
	double DropSeconds = 3.0;
	/** An idle robot drives to its home spot (or a free dock / parking spot) after this long (s). */
	double IdleReturnSeconds = 5.0;
	/** KPIs ignore events before this simulated time (s). */
	double WarmupSeconds = 0.0;
	/** Saturated demand: keep at least this many random transport orders (pickup -> station) queued. 0 = off. */
	int32 SaturateQueue = 0;
	/** Seed of the demand generator. */
	int32 Seed = 1;
	/** Safety scanner fields (robot spec "safety" block). Off = robots do not see each other. */
	ETwinSafetyMode SafetyMode = ETwinSafetyMode::SpeedLinked;
	/** Navigation mode: Rail (v1 AGV-style) vs HybridAmr (v2 ORCA + local detour + smooth corners + reroute). */
	ETwinNavMode NavMode = ETwinNavMode::Rail;
	/** v2 ACS battery & charging policy (Off = v1 compatibility). */
	ETwinChargePolicy ChargePolicy = ETwinChargePolicy::Off;
	/** Battery drain multiplier (1.0 = real Watt-hour rate; >1 accelerates charge cycles for bench scenarios). */
	double BatteryDrainScale = 1.0;
	/** v2 ACS dispatcher policy. */
	ETwinDispatchPolicy DispatchPolicy = ETwinDispatchPolicy::Greedy;
	/** Generate factory JIT / WIP / milkrun demand when layout has production cells. */
	bool bFactoryJitDemand = false;
	/** A robot in a protective stop this long is moved aside by an operator (counted as an intervention) (s). */
	double InterventionSeconds = 30.0;
	/** Time an intervention costs before the robot resumes (s). */
	double InterventionPenaltySeconds = 60.0;
	/** Workers walking the layout's worker routes (none by default). */
	FTwinWorkerParams Workers;
	/** Reported in the KPI file. */
	FString ScenarioId;
};

/** Run totals. Everything except the per-robot totals in FTwinFleetRobot counts only after the warm-up. */
struct TWINFLEET_API FTwinFleetKpi
{
	double MeasuredSeconds = 0.0;
	int32 OrdersCreated = 0;
	int32 OrdersDone = 0;
	int32 OrdersFailed = 0;
	/** Assignment -> done (s), summed over measured orders. */
	double CycleSecondsSum = 0.0;
	/** Creation -> assignment (s), summed over measured orders. */
	double QueueSecondsSum = 0.0;
	/** Robot-seconds stopped by traffic control. */
	double TrafficWaitSeconds = 0.0;
	/** Robot-seconds with an order. */
	double BusySeconds = 0.0;
	double DrivenMeters = 0.0;
	int32 Deadlocks = 0;
	int32 DeadlockReplans = 0;
	int32 DeadlockEvacuations = 0;
	int32 DeadlocksUnresolved = 0;
	int32 Stalls = 0;
	/** Idle robots moved out of the way of a waiting robot. */
	int32 Nudges = 0;
	/** Footprint overlaps (pairs that start touching). */
	int32 Collisions = 0;
	/** Smallest distance between two robot centres (m). */
	double MinCenterDistance = TNumericLimits<double>::Max();
	/** Safety: entries into a protective stop, robot-seconds stopped / slowed by fields, operator interventions. */
	int32 ProtectiveStops = 0;
	double ProtectiveSeconds = 0.0;
	double WarningSeconds = 0.0;
	int32 Interventions = 0;
	double RecoverSeconds = 0.0;
	/** Workers: protective stops caused by a worker in the field, footprint contacts, close calls (< 0.3 m), smallest gap (m). */
	int32 ProtectiveStopsByWorkers = 0;
	int32 WorkerContacts = 0;
	int32 WorkerCloseCalls = 0;
	double MinWorkerGap = TNumericLimits<double>::Max();
	/** Robot-seconds waiting per node (traffic heat map). */
	TArray<double> NodeWaitSeconds;
	/** v2 Hybrid AMR metrics. */
	double LocalAvoidanceSeconds = 0.0;
	int32 LocalDetours = 0;
	int32 DynamicReroutes = 0;
	/** v2 ACS Battery, Production Cell, and Facility Interlock metrics. */
	double ChargingSeconds = 0.0;
	int32 LowBatteryEvents = 0;
	double LineStarvationSeconds = 0.0;
	int32 LineStarvationEvents = 0;
	double DoorWaitSeconds = 0.0;
};

/** Something that happened in the fleet (control UI alarm list, external status messages). */
enum class ETwinFleetEventKind : uint8
{
	OrderQueued,
	OrderAssigned,
	OrderDone,
	OrderFailed,
	/** A robot entered a protective stop. */
	ProtectiveStop,
	/** An operator moved a robot stuck in a protective stop. */
	Intervention,
	/** Wait-for cycle found by traffic control. */
	Deadlock,
	/** A robot waited for others longer than the stall time outside a cycle. */
	Stall,
	/** Two robot footprints started touching. */
	Collision,
	/** A worker body and a robot footprint started touching. */
	WorkerContact,
	/** A production cell buffer hit zero (Line Starvation). */
	LineStarvation,
	/** A robot dropped below critical battery threshold. */
	LowBattery,
	/** Operator or VDA 5050 command/zone control applied. */
	OperatorAction
};

enum class ETwinFleetSeverity : uint8
{
	Info,
	Warning,
	Alarm
};

TWINFLEET_API const TCHAR* LexToString(ETwinFleetEventKind Kind);
TWINFLEET_API const TCHAR* LexToString(ETwinFleetSeverity Severity);
TWINFLEET_API ETwinFleetSeverity SeverityOf(ETwinFleetEventKind Kind);

struct TWINFLEET_API FTwinFleetEvent
{
	/** Increases by one per event over the whole run (kept when old events are trimmed). */
	int64 Seq = 0;
	/** Simulated time (s). */
	double Time = 0.0;
	ETwinFleetEventKind Kind = ETwinFleetEventKind::OrderQueued;
	int32 Robot = INDEX_NONE;
	/** Index into FTwinFleetSim::GetOrders(), INDEX_NONE if not about an order. */
	int32 Order = INDEX_NONE;
	FString Text;
};

/**
 * Fleet simulation without engine objects: layout, travel graph, robots, orders, dispatcher, traffic control,
 * deadlock handling and KPIs on a fixed-step clock. Deterministic for a given setup, seed and call sequence.
 * UTwinFleetSubsystem wraps it for the game world; the TwinFleetSim commandlet and the tests run it headless.
 *
 * Per step: generate demand -> assign queued orders to idle robots (priority, then FIFO; each order goes to the idle
 * robot with the fastest A* time to its first task) -> per robot (rotating start for fairness): reserve ahead,
 * follow the path, release behind, run tasks -> resolve deadlocks -> count footprint overlaps.
 *
 * Safety: robots that drive scan at the scanner rate (2D, against walls, racks and the other robots' footprints) and
 * check the scan points against the field of their speed band; the field state machine caps the command (warning)
 * or stops the robot (protective, automatic restart). A protective stop longer than InterventionSeconds counts as an
 * operator intervention: the robot is moved to the nearest free node and resumes after InterventionPenaltySeconds.
 *
 * Deadlock resolution: the robot of the wait cycle that yields first (lowest order priority, then most recent
 * assignment, then highest id; robots that gave way in the last RepeatVictimSeconds go last) replans around what
 * the others hold; if its goal is held, or it gave way recently, it evacuates to the nearest free node off the
 * others' remaining paths and resumes from there (avoiding corridors locked by others).
 */
class TWINFLEET_API FTwinFleetSim
{
public:
	bool Setup(const FString& LayoutPath, const FString& RobotSpecPath, const FTwinFleetConfig& InConfig, FString& OutError);
	bool Setup(const FString& LayoutPath, const TArray<FString>& RobotSpecPaths, const FTwinFleetConfig& InConfig, FString& OutError);
	void Setup(const FTwinLayout& InLayout, const FTwinRobotSpec& InSpec, const FTwinFleetConfig& InConfig);
	void Setup(const FTwinLayout& InLayout, const TArray<FTwinRobotSpec>& InSpecs, const FTwinFleetConfig& InConfig);

	/** Default start nodes: docks, parking spots, then lane nodes spread over the floor. */
	TArray<int32> StartNodes(int32 Count) const;

	/** Add a robot standing on a node (facing the node heading). Returns its id, INDEX_NONE if the node is taken. */
	int32 AddRobot(int32 StartNode, int32 SpecIndex = 0);

	/** Queue an order (optionally for one robot only). Returns its index in GetOrders(). */
	int32 SubmitOrder(const FString& Id, TArray<FTwinTask> Tasks, int32 Priority = 0, const FString& Macro = FString(),
		int32 RequiredRobot = INDEX_NONE, const FString& RequiredCapability = FString());
	/** Queue a transport (pickup at From, drop at To). */
	int32 SubmitTransport(int32 FromNode, int32 ToNode, int32 Priority = 0);
	/** Queue an order once the sim time reaches AtSeconds (scenario files). */
	void ScheduleOrder(double AtSeconds, const FString& Id, TArray<FTwinTask> Tasks, int32 Priority = 0, const FString& Macro = FString(),
		int32 RequiredRobot = INDEX_NONE, const FString& RequiredCapability = FString());

	void Step();
	void StepN(int32 NumSteps);

	const FTwinLayout& GetLayout() const { return Layout; }
	const FTwinFleetGraph& GetGraph() const { return Graph; }
	const FTwinRobotSpec& GetRobotSpec() const { return RobotSpec; }
	const FTwinRobotSpec& GetRobotSpec(int32 RobotId) const;
	const TArray<FTwinRobotSpec>& GetRobotSpecs() const { return RobotSpecs; }
	const FTwinTrafficController& GetTraffic() const { return Traffic; }
	const FTwinFleetConfig& GetConfig() const { return Config; }
	const TArray<FTwinFleetRobot>& GetRobots() const { return Robots; }
	const TArray<FTwinDoorRuntime>& GetDoors() const { return Doors; }
	const TArray<FTwinCellRuntime>& GetCells() const { return Cells; }
	bool IsMaintenanceZoneActive(const FString& ZoneId) const { return ActiveMaintenanceZones.Contains(ZoneId); }

	// Live ACS / VDA 5050 operator controls
	bool SetRobotPaused(int32 RobotId, bool bPaused);
	bool SendRobotToCharge(int32 RobotId);
	bool CancelRobotOrder(int32 RobotId);
	bool SetRobotFault(int32 RobotId, bool bFault);
	bool SetDynamicObstacleActive(const FString& ObstacleId, bool bActive);
	bool SetMaintenanceZoneActive(const FString& ZoneId, bool bActive);
	bool SubmitUrgentCellJit(const FString& CellId);
	const TArray<FTwinOrder>& GetOrders() const { return Orders; }
	const FTwinFleetKpi& GetKpi() const { return Kpi; }
	int32 NumQueued() const { return Queue.Num(); }
	double GetSimTime() const { return static_cast<double>(StepCount) * StepSeconds; }
	double GetStepSeconds() const { return StepSeconds; }
	int64 GetStepCount() const { return StepCount; }
	bool IsReady() const { return bReady; }
	/** Stopped by traffic control. */
	bool IsWaiting(const FTwinFleetRobot& Robot) const { return Traffic.IsEnabled() && Robot.Follower.IsHeld(); }
	bool IsSafetyOn() const { return Config.SafetyMode != ETwinSafetyMode::Off; }
	const FTwinWorkerCrowd& GetWorkers() const { return Crowd; }
	/** Scanner hit ids at or above this are workers (id - WorkerIdBase = worker index). */
	static constexpr int32 WorkerIdBase = 100000;
	/** Gap between a worker's body and a robot footprint (m, <= 0 = touching). */
	double WorkerGap(const FTwinWorker& Worker, const FTwinFleetRobot& Robot) const;
	const FTwinSafetyFieldSet& GetSafetyFields() const { return SafetyFields; }
	/** Hash of all robot poses sampled once per simulated second (determinism check). */
	FString TrajectoryHash() const;
	/** KPI report, format "amrtwin-kpi" v1. */
	FString KpiJson() const;

	const TArray<FTwinScanObstacle>& GetActiveStaticBoxes() const { return ActiveStaticBoxes; }
	bool IsDynamicObstacleActive(int32 Index) const;

	/**
	 * Recent events, oldest first (the log keeps at least the last MaxEvents / 2). Consumers remember the Seq of the
	 * last event they handled and read the ones after it. Recording events does not change the simulation.
	 */
	const TArray<FTwinFleetEvent>& GetEvents() const { return Events; }
	/** Seq the next event will get (= number of events so far). */
	int64 GetNextEventSeq() const { return NextEventSeq; }
	static constexpr int32 MaxEvents = 2048;

private:
	void Emit(ETwinFleetEventKind Kind, int32 RobotId, int32 OrderIndex, FString Text);
	/** "robot AMR-02", "worker 3" or "wall/rack" for a scanner hit id. */
	FString DescribeHit(int32 HitId) const;

	void FeedDemand();
	void Dispatch();
	void StepRobot(FTwinFleetRobot& Robot, bool bMeasure);
	bool NavigateTo(FTwinFleetRobot& Robot, int32 Goal, const TSet<int32>* Avoid = nullptr,
		const TMap<int32, double>* EdgePenalties = nullptr, const TSet<int32>* BlockedEdges = nullptr);
	double EdgeLateralTolerance(int32 RobotIndex, int32 FromNode, int32 ToNode, const FVector2D& Pos, const FVector2D& Target) const;
	bool TryDynamicReroute(FTwinFleetRobot& Robot);
	void BuildDynamicStaticObstacles();
	void StepDoors();
	void StepCells(bool bMeasure);
	void StepBattery(FTwinFleetRobot& Robot, bool bMeasure);
	int32 ReserveFreeCharger(int32 RobotId);
	void ReleaseCharger(int32 RobotId);
	void OnCellDelivery(int32 NodeIndex);
	bool IsDoorBlocked(const FTwinFleetRobot& Robot) const;
	bool RobotMatchesOrder(const FTwinFleetRobot& Robot, const FTwinOrder& Order) const;
	TSet<int32> DynamicBlockedEdges() const;
	void OnArrived(FTwinFleetRobot& Robot);
	void StartTask(FTwinFleetRobot& Robot, const TSet<int32>* Avoid = nullptr);
	void BeginWork(FTwinFleetRobot& Robot);
	void FinishTask(FTwinFleetRobot& Robot);
	void FailOrder(FTwinFleetRobot& Robot, const FString& Reason);
	bool ReturnHome(FTwinFleetRobot& Robot, const TSet<int32>* Exclude = nullptr);
	bool IsClaimed(int32 Node, int32 ExceptRobot) const;

	void ResolveDeadlocks(bool bMeasure);
	/** 1 = replanned, 2 = evacuated, 0 = nothing possible. */
	int32 TryUnblock(FTwinFleetRobot& Victim, const TArray<int32>& Others, bool bAllowReplan = true);
	int32 FindRefuge(const FTwinFleetRobot& Robot, const TArray<int32>& Others, TSet<int32>& OutBlocked) const;
	TSet<int32> RemainingPathNodes(const TArray<int32>& RobotIds) const;
	TSet<int32> LockedInteriorsExcept(int32 Robot) const;
	bool Yields(const FTwinFleetRobot& A, const FTwinFleetRobot& B) const;

	void ApplySafety(FTwinFleetRobot& Robot, bool bMeasure);
	void CheckInterventions(bool bMeasure);
	void Intervene(FTwinFleetRobot& Robot, bool bMeasure);
	void CountCollisions(bool bMeasure);
	void MeasureWorkers(bool bMeasure);
	void HashPoses();

	FTwinLayout Layout;
	FTwinFleetGraph Graph;
	FTwinRobotSpec RobotSpec;
	TArray<FTwinRobotSpec> RobotSpecs;
	FTwinFleetConfig Config;
	FTwinTrafficController Traffic;
	TArray<FTwinFleetRobot> Robots;
	TArray<FTwinOrder> Orders;
	TArray<int32> Queue;
	struct FScheduled
	{
		double AtSeconds = 0.0;
		FString Id;
		TArray<FTwinTask> Tasks;
		int32 Priority = 0;
		FString Macro;
		int32 RequiredRobot = INDEX_NONE;
		FString RequiredCapability;
	};
	/** Sorted by time (stable). */
	TArray<FScheduled> Scheduled;
	FTwinFleetKpi Kpi;
	FRandomStream Random;
	TArray<int32> PickupNodes;
	TArray<int32> StationNodes;
	TArray<int32> ChargerNodes;
	TMap<int32, int32> ChargerOwners;
	TArray<FTwinDoorRuntime> Doors;
	TArray<FTwinCellRuntime> Cells;
	TSet<FString> ActiveMaintenanceZones;
	TMap<int32, double> StationSeconds;
	TSet<uint64> Overlapping;
	FTwinSafetyFieldSet SafetyFields;
	FTwinWorkerCrowd Crowd;
	TSet<int64> WorkerContactPairs;
	TSet<int64> WorkerClosePairs;
	/** Walls, racks, conveyors; robot footprints are appended each step. */
	TArray<FTwinScanObstacle> StaticObstacles;
	/** Walls, racks, conveyors, plus currently active dynamic obstacles/closed doors. */
	TArray<FTwinScanObstacle> ActiveStaticBoxes;
	TMap<FString, bool> DynamicObstacleOverrides;
	TArray<FTwinAvoidAgent> MovingAgents;
	TArray<FTwinScanObstacle> Obstacles;
	TArray<FTwinFleetEvent> Events;
	int64 NextEventSeq = 0;
	uint64 PoseHash = 14695981039346656037ull;
	double StepSeconds = 0.02;
	int64 StepCount = 0;
	bool bReady = false;
};
