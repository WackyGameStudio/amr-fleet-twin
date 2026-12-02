#pragma once

#include "CoreMinimal.h"
#include "TwinDiffDriveModel.h"
#include "TwinPathFollower.h"
#include "TwinSafetyField.h"

struct TWINFLEET_API FTwinBatteryParams
{
	double CapacityWh = 240.0;
	double DrainIdleW = 25.0;
	double DrainDriveW = 110.0;
	double DrainLoadedW = 150.0;
	double ChargePowerW = 600.0;
	double CriticalSoc = 0.22;
	double OpportunitySoc = 0.55;
	double ResumeSoc = 0.85;
};

/** Robot type (robots/*.json, format "amrtwin-robot" v1). */
struct TWINFLEET_API FTwinRobotSpec
{
	FString Id;
	FString Capability = TEXT("tote");
	/** Footprint (m): length along the heading, width, body height. */
	double Length = 0.7;
	double Width = 0.5;
	double Height = 0.35;
	FTwinDiffDriveParams Dynamics;
	FTwinFollowerParams Follower;
	/** Safety scanner and fields ("safety" block; defaults when absent). */
	FTwinSafetyParams Safety;
	FTwinBatteryParams Battery;

	static bool Parse(const FString& Text, const FString& SourceName, FTwinRobotSpec& Out, FString& OutErrors);
	static bool LoadFile(const FString& Path, FTwinRobotSpec& Out, FString& OutErrors);
};

enum class ETwinRobotActivity : uint8
{
	/** No order. */
	Idle,
	/** Driving to the current task node. */
	Travel,
	/** Loading, unloading or waiting at the task node. */
	Work,
	/** No order, driving to its home spot. */
	Return,
	/** Stuck in a protective stop too long: moved aside by an operator, waiting out the intervention time. */
	Recover,
	/** Driving to or docked at a charging station. */
	Charge,
	/** Paused by operator / VDA 5050 instantAction. */
	Paused,
	/** Fault state requiring operator clear/recovery. */
	Fault
};

TWINFLEET_API const TCHAR* LexToString(ETwinRobotActivity Activity);

	/** One simulated robot. Owned and stepped by FTwinFleetSim. */
struct TWINFLEET_API FTwinFleetRobot
{
	int32 Id = INDEX_NONE;
	int32 SpecIndex = 0;
	FString Name;
	FTwinDiffDriveState State;
	FTwinDiffDriveCommand LastCommand;
	FTwinPathFollower Follower;

	/** Last node the robot stopped at or passed (graph index). */
	int32 Node = INDEX_NONE;
	/** Node the current path leads to, INDEX_NONE without a path. */
	int32 GoalNode = INDEX_NONE;
	TArray<int32> PathNodes;
	/** Parking spot or dock the robot returns to when idle (INDEX_NONE = none). */
	int32 HomeNode = INDEX_NONE;

	ETwinRobotActivity Activity = ETwinRobotActivity::Idle;
	/** Index into the fleet's order list, INDEX_NONE when idle. */
	int32 Order = INDEX_NONE;
	int32 TaskIndex = 0;
	double WorkLeft = 0.0;
	double IdleSeconds = 0.0;
	/** Refuge the robot was sent to by deadlock resolution; the task is resumed when it gets there. */
	int32 DetourNode = INDEX_NONE;
	/** Sim time this robot last gave way in a deadlock (a repeat victim evacuates instead of replanning). */
	double LastGaveWay = -1.0e9;
	FTwinSafetyMonitor Safety;
	double RecoverLeft = 0.0;

	// v2.0 AMR Hybrid Navigation state
	bool bAvoiding = false;
	FVector2D AvoidVector = FVector2D::ZeroVector;
	double AvoidStuckSeconds = 0.0;
	double LastRerouteTime = -1.0e9;
	double BackUpLeft = 0.0;
	int32 LocalDetours = 0;
	int32 DynamicReroutes = 0;

	// v2.0 ACS / Battery / Payload / Operator state
	double BatterySoc = 0.90;
	bool bCarryingPayload = false;
	bool bPaused = false;
	bool bFaulted = false;
	bool bGoingToCharge = false;
	int32 ChargerNode = INDEX_NONE;
	double ChargingSeconds = 0.0;
	int32 LowBatteryEvents = 0;

	// Totals (whole run)
	double DrivenDistance = 0.0;
	double WaitSeconds = 0.0;
	double BusySeconds = 0.0;
	int32 OrdersDone = 0;
	int32 Deadlocks = 0;
	int32 ProtectiveStops = 0;
	double ProtectiveSeconds = 0.0;
	int32 Interventions = 0;
};
