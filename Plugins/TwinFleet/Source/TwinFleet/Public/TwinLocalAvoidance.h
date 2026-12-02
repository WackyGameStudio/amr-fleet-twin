#pragma once

#include "CoreMinimal.h"
#include "TwinDiffDriveModel.h"

struct FTwinScanObstacle;
struct FTwinFollowerParams;

struct TWINFLEET_API FTwinAvoidAgent
{
	int32 Id = INDEX_NONE;
	FVector2D Position = FVector2D::ZeroVector;
	FVector2D Velocity = FVector2D::ZeroVector;
	double Radius = 0.45;
	/** True for workers (100% yield responsibility); false for reciprocal ORCA AMRs (50% shared). */
	bool bNonCooperating = false;
};

struct TWINFLEET_API FTwinLocalAvoidanceInput
{
	int32 SelfId = INDEX_NONE;
	FTwinDiffDriveState State;
	double RobotLength = 0.7;
	double RobotWidth = 0.5;
	FTwinDiffDriveParams Dynamics;
	double StepSeconds = 0.02;

	FVector2D TargetPoint = FVector2D::ZeroVector;
	double DesiredSpeed = 1.0;

	FVector2D LaneA = FVector2D::ZeroVector;
	FVector2D LaneB = FVector2D::ZeroVector;
	double AllowedLateralDeviation = 1.2;

	const TArray<FTwinAvoidAgent>* MovingAgents = nullptr;
	const TArray<FTwinScanObstacle>* StaticBoxes = nullptr;
};

struct TWINFLEET_API FTwinLocalAvoidanceOutput
{
	FTwinDiffDriveCommand Command;
	bool bAvoiding = false;
	FVector2D PreferredVelocity = FVector2D::ZeroVector;
	FVector2D AvoidVelocity = FVector2D::ZeroVector;
};

/**
 * Deterministic 2D ORCA / Velocity-Obstacle + differential-drive velocity sampler.
 * Used in HybridAmr mode when edges/sectors permit lateral detour tolerance (> 0).
 */
class TWINFLEET_API FTwinLocalAvoidance
{
public:
	static void ComputeCommand(const FTwinLocalAvoidanceInput& In, FTwinLocalAvoidanceOutput& Out);
};
