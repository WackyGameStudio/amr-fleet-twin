#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "TwinFleetScenario.h"
#include "TwinFleetSim.h"

#include "TwinFleetSubsystem.generated.h"

/**
 * Runs the fleet simulation (FTwinFleetSim) of one world and keeps the robot visuals in sync.
 *
 * The clock is independent of rendering: every tick advances whole fixed steps (1 / StepHz) for
 * DeltaTime * TimeScale of simulated time, so the same scenario gives the same trajectories at any frame rate
 * or speed-up. Robot actors are only visuals; their transforms are written after stepping.
 *
 * Command line: -AmrTimeScale=<x> (default 1).
 */
UCLASS()
class TWINFLEET_API UTwinFleetSubsystem : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override;
	virtual bool IsTickable() const override { return Sim.IsReady(); }

	/** Load layout and robot type (paths relative to the project directory are allowed). */
	bool Setup(const FString& LayoutPath, const FString& RobotSpecPath, const FTwinFleetConfig& Config, FString& OutError);

	/** Set up a scenario (layout, robots, orders) and spawn a visual for every robot. */
	bool SetupScenario(const FTwinScenario& Scenario, TSubclassOf<AActor> VisualClass, FString& OutError);

	/** World transform of the layout frame (ROS metres -> Unreal). Default: identity at the world origin. */
	void SetFrameToWorld(const FTransform& InFrameToWorld) { FrameToWorld = InFrameToWorld; }
	const FTransform& GetFrameToWorld() const { return FrameToWorld; }

	/** Add a robot on a node with an optional visual actor. Returns the robot id (INDEX_NONE if the node is taken). */
	int32 AddRobot(int32 StartNode, TSubclassOf<AActor> VisualClass = nullptr);

	/** Advance exactly NumSteps fixed steps. */
	void StepFixed(int32 NumSteps);

	FTransform RobotWorldTransform(const FTwinFleetRobot& Robot) const;
	FVector LayoutToWorld(const FVector2D& Position, double ZMeters = 0.0) const;

	FTwinFleetSim& GetSim() { return Sim; }
	const FTwinFleetSim& GetSim() const { return Sim; }
	const FTwinLayout& GetLayout() const { return Sim.GetLayout(); }
	const FTwinRobotSpec& GetRobotSpec() const { return Sim.GetRobotSpec(); }
	const TArray<FTwinFleetRobot>& GetRobots() const { return Sim.GetRobots(); }
	double GetSimTime() const { return Sim.GetSimTime(); }
	bool IsReady() const { return Sim.IsReady(); }

	/** Display colour of a robot (paths, reservations, deck). */
	static FLinearColor RobotColor(int32 RobotId);

	UPROPERTY(EditAnywhere, Category = "Twin|Fleet")
	double TimeScale = 1.0;

	/** Draw planned paths and reservations with debug lines. */
	UPROPERTY(EditAnywhere, Category = "Twin|Fleet")
	bool bDrawPaths = true;

	/** Draw the active safety fields (warning yellow, protective red) of driving robots. */
	UPROPERTY(EditAnywhere, Category = "Twin|Fleet")
	bool bDrawSafety = true;

	/** Upper bound on fixed steps per frame, so a hitch cannot stall the game thread. */
	UPROPERTY(EditAnywhere, Category = "Twin|Fleet")
	int32 MaxStepsPerTick = 2000;

private:
	void SpawnVisual(int32 RobotId, TSubclassOf<AActor> VisualClass);
	void ApplyVisuals() const;
	void DrawDebug() const;

	FTwinFleetSim Sim;
	TArray<TWeakObjectPtr<AActor>> Visuals;
	TArray<TWeakObjectPtr<AActor>> WorkerVisuals;
	FTransform FrameToWorld = FTransform::Identity;
	double TimeAccumulator = 0.0;
};
