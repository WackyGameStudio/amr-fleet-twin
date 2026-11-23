#pragma once

#include "CoreMinimal.h"
#include "Commandlets/Commandlet.h"

#include "TwinFleetSimCommandlet.generated.h"

/**
 * Headless fleet runs (no world, no rendering) with a KPI report per run (format "amrtwin-kpi" v1).
 *
 * One run, from a scenario file and/or command-line overrides:
 *   UnrealEditor-Cmd.exe AmrFleetTwin.uproject -run=TwinFleetSim [-Scenario=scenarios/base_w1.json]
 *       [-Layout=w1_base] [-Robot=robots/amr_small.json] [-Robots=8] [-Traffic=on|off]
 *       [-Safety=off|speed_linked|fixed_large] [-Seconds=3600] [-Warmup=300] [-Seed=1] [-Queue=<robots>]
 *       [-Lookahead=2] [-Pick=4] [-Out=<kpi.json>] -unattended -nullrhi
 *
 * Many runs in one process (the engine starts once; used by python -m amr_fleet_twin.runner):
 *   ... -run=TwinFleetSim -Batch=<batch.json>     {"runs": [{"scenario": "<resolved scenario>", "out": "<kpi.json>"}]}
 *
 * Exit code 0 when every run completed (KPIs are reported, not judged), 1 otherwise.
 */
UCLASS()
class UTwinFleetSimCommandlet : public UCommandlet
{
	GENERATED_BODY()

public:
	UTwinFleetSimCommandlet();
	virtual int32 Main(const FString& Params) override;
};
