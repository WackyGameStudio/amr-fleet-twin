#pragma once

#include "CoreMinimal.h"
#include "TwinFleetOrders.h"
#include "TwinFleetSim.h"

/** Order in a scenario file: a macro with slots, or an explicit task list. Node ids are layout ids. */
struct TWINFLEET_API FTwinScenarioOrder
{
	FString Id;
	double AtSeconds = 0.0;
	int32 Priority = 0;
	/** Robot index that must take the order ("robot": 0-based), INDEX_NONE = any. */
	int32 Robot = INDEX_NONE;
	/** Required robot capability ("tote" | "pallet"), empty = any. */
	FString Capability;
	/** "transport" (slots from / to) or empty for explicit tasks. */
	FString Macro;
	TMap<FString, FString> Slots;
	struct FTask
	{
		ETwinTaskKind Kind = ETwinTaskKind::Move;
		FString Node;
		double Seconds = 0.0;
	};
	TArray<FTask> Tasks;
};

/**
 * One simulation run (scenarios/*.json, format "amrtwin-scenario" v1). The batch runner writes one resolved file per
 * run; the game and the TwinFleetSim commandlet read the same format.
 *
 *   {"format": "amrtwin-scenario", "format_version": 1, "id": "e1_base",
 *    "layout": "layouts/w1_base.json", "robot": "robots/amr_small.json", "robots": 8, "start_nodes": [],
 *    "duration_s": 3600, "warmup_s": 300, "seed": 1,
 *    "traffic": {"enabled": true, "lookahead_nodes": 2},
 *    "safety": {"mode": "speed_linked", "intervention_s": 30, "intervention_penalty_s": 60},
 *    "workers": {"count": 3, "radius": 0.25, "pause_jitter": 0.5, "turn_around_s": 3},
 *    "demand": {"mode": "saturate", "queue": 0, "pick_s": 4, "drop_s": 3},
 *    "orders": [{"id": "o1", "at_s": 0, "macro": "transport", "from": "A1_3", "to": "S1"},
 *               {"id": "o2", "tasks": [{"kind": "move", "node": "D0"}, {"kind": "wait", "s": 5}]}]}
 *
 * demand.mode "saturate" keeps queue (0 = number of robots) random transports queued; "none" runs only the listed orders.
 */
struct TWINFLEET_API FTwinScenario
{
	FString Id = TEXT("default");
	FString Description;
	FString SourcePath;
	FString LayoutPath = TEXT("layouts/w1_base.json");
	FString RobotPath = TEXT("robots/amr_small.json");
	struct FFleetGroup
	{
		FString RobotPath;
		int32 Count = 0;
	};
	TArray<FFleetGroup> FleetGroups;
	int32 NumRobots = 4;
	TArray<FString> StartNodes;
	double DurationSeconds = 3600.0;
	bool bSaturate = true;
	/** Saturated demand queue length; 0 = number of robots. */
	int32 QueueLength = 0;
	FTwinFleetConfig Config;
	TArray<FTwinScenarioOrder> Orders;

	static bool Parse(const FString& Text, const FString& SourceName, FTwinScenario& Out, FString& OutErrors);
	static bool LoadFile(const FString& Path, FTwinScenario& Out, FString& OutErrors);

	/**
	 * Override fields from a command line: <Prefix>Layout= (id or path), Robot=, Robots=, Traffic=on|off,
	 * Safety=off|speed_linked|fixed_large, Seed=, Seconds=, Warmup=, Queue=, Lookahead=, Pick=, Workers=. Returns false on a bad value.
	 */
	bool ApplyCommandLine(const TCHAR* CommandLine, const TCHAR* Prefix, FString& OutError);

	/** Set up the sim: layout, robot type, config, robots on their start nodes, scripted orders. */
	bool Instantiate(FTwinFleetSim& Sim, FString& OutError) const;
};
