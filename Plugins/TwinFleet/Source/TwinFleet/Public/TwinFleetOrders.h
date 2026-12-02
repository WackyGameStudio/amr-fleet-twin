#pragma once

#include "CoreMinimal.h"

/** Unit of work for one robot. */
enum class ETwinTaskKind : uint8
{
	/** Drive to the node. */
	Move,
	/** Drive to the node and load (pick time from the fleet config, or Seconds if > 0). */
	Pickup,
	/** Drive to the node and unload (station transfer time at a station node, else the fleet config, or Seconds if > 0). */
	Drop,
	/** Stay Seconds where the robot is (Node unused). */
	Wait
};

struct TWINFLEET_API FTwinTask
{
	ETwinTaskKind Kind = ETwinTaskKind::Move;
	int32 Node = INDEX_NONE;
	/** Work time override (s); <= 0 = default for the kind. */
	double Seconds = 0.0;
};

enum class ETwinOrderState : uint8
{
	Queued,
	Assigned,
	Done,
	Failed
};

/** A job for the fleet: a task list executed in order by one robot. */
struct TWINFLEET_API FTwinOrder
{
	FString Id;
	/** Macro the tasks came from (empty for explicit task lists). */
	FString Macro;
	/** Higher first. */
	int32 Priority = 0;
	/** Only this robot may take the order (INDEX_NONE = any idle robot). */
	int32 RequiredRobot = INDEX_NONE;
	/** Required capability ("tote" | "pallet"), empty matches any robot. */
	FString RequiredCapability;
	TArray<FTwinTask> Tasks;

	ETwinOrderState State = ETwinOrderState::Queued;
	int32 Robot = INDEX_NONE;
	double CreatedTime = 0.0;
	double AssignedTime = -1.0;
	double DoneTime = -1.0;
	FString FailReason;
};

/** Named task template with node slots, e.g. transport = pickup($from) -> drop($to). */
struct TWINFLEET_API FTwinMacro
{
	struct FStep
	{
		ETwinTaskKind Kind = ETwinTaskKind::Move;
		/** Slot name bound per order ("from", "to"); empty for Wait. */
		FString Slot;
		double Seconds = 0.0;
	};

	FString Name;
	TArray<FStep> Steps;

	/** Bind slots to nodes. False (with OutError) if a slot is missing. */
	bool Expand(const TMap<FString, int32>& Slots, TArray<FTwinTask>& OutTasks, FString& OutError) const;

	/** Built-in: pickup at "from", drop at "to". */
	static FTwinMacro Transport();
};

TWINFLEET_API const TCHAR* LexToString(ETwinTaskKind Kind);
TWINFLEET_API const TCHAR* LexToString(ETwinOrderState State);
