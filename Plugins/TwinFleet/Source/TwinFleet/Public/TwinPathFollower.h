#pragma once

#include "CoreMinimal.h"
#include "TwinDiffDriveModel.h"

class FJsonObject;
class FTwinJsonReader;

struct TWINFLEET_API FTwinFollowerParams
{
	/** Pure-pursuit lookahead (m). */
	double Lookahead = 0.8;
	/** Turns sharper than this at a waypoint are taken by stopping and rotating in place (deg). */
	double RotateInPlaceDeg = 35.0;
	/** Smooth corner following in HybridAmr mode: corners gentler than SmoothRotateThresholdDeg are driven continuously. */
	bool bSmoothCorners = false;
	double SmoothRotateThresholdDeg = 115.0;
	double MaxLateralAccel = 0.8;
	/** Position tolerance at stop points (m). */
	double GoalTolerance = 0.05;
	/** Heading tolerance when rotating in place (deg). */
	double HeadingToleranceDeg = 3.0;
	/** Speed through gentle corners (m/s). */
	double CornerSpeed = 0.4;
	/** Yaw-rate gain on heading error while rotating in place (1/s). */
	double YawGain = 2.5;

	/** Read a "follower" block (all keys optional). */
	void ReadJson(FTwinJsonReader& Reader, const TSharedPtr<FJsonObject>& Object, const FString& Where);
};

enum class ETwinFollowerMode : uint8
{
	Idle,
	Rotate,
	Drive,
	FinalRotate,
	Done
};

/**
 * Follows a polyline with a differential-drive robot.
 *
 * - Sharp corners (> RotateInPlaceDeg) and the end of the path are stop points: the robot decelerates to stop on
 *   the point, rotates in place toward the next segment (or the final heading), then continues.
 * - Between stop points: pure pursuit on a lookahead point that never passes the next stop point, speed limited by
 *   the segment limit, a corner-speed profile and a stopping-distance profile sqrt(2 * decel * distance).
 *
 * - Traffic control can set a hold point: the robot stops on it (and may pre-align toward the next segment) until
 *   the hold moves further along the path.
 *
 * Pure logic (no engine objects), deterministic, unit tested.
 */
class TWINFLEET_API FTwinPathFollower
{
public:
	/** Points in the ROS frame (m). SegmentSpeedLimits[i] applies to Points[i] -> Points[i + 1] (m/s, 0 = none). */
	void SetPath(TArray<FVector2D> InPoints, TArray<double> InSegmentSpeedLimits, TOptional<double> InFinalYaw);
	void Clear();

	/** Last point the robot may reach (stops there). INDEX_NONE = no hold (drive to the end). Reset by SetPath. */
	void SetHold(int32 PointIndex) { Hold = PointIndex; }
	int32 GetHold() const { return Hold; }
	/** Stopped (or pre-aligning) at the hold point with path left beyond it. */
	bool IsHeld() const;

	FTwinDiffDriveCommand Update(const FTwinDiffDriveState& State, const FTwinDiffDriveParams& Dynamics, const FTwinFollowerParams& Params);
	/** Compute desired Pure-Pursuit target point and reference speed for local avoidance (without advancing internal Segment/Mode). */
	bool ComputeGuidance(const FTwinDiffDriveState& State, const FTwinDiffDriveParams& Dynamics, const FTwinFollowerParams& Params,
		FVector2D& OutTargetPoint, double& OutDesiredSpeed) const;

	ETwinFollowerMode GetMode() const { return Mode; }
	bool IsDone() const { return Mode == ETwinFollowerMode::Done; }
	bool IsActive() const { return Mode != ETwinFollowerMode::Idle && Mode != ETwinFollowerMode::Done; }
	int32 GetSegment() const { return Segment; }
	const TArray<FVector2D>& GetPoints() const { return Points; }
	/** Remaining path length from the robot's projection (m). */
	double GetRemainingDistance() const { return Remaining; }

private:
	bool IsStopPoint(int32 PointIndex, const FTwinFollowerParams& Params) const;
	double TurnAngleAt(int32 PointIndex) const;
	int32 NextStopPoint(int32 FromSegment, const FTwinFollowerParams& Params) const;
	double PathDistance(int32 Segment, const FVector2D& From, int32 ToPoint) const;
	double SegmentYaw(int32 SegmentIndex) const;

	TArray<FVector2D> Points;
	TArray<double> SegmentSpeedLimits;
	TOptional<double> FinalYaw;
	ETwinFollowerMode Mode = ETwinFollowerMode::Idle;
	int32 Segment = 0;
	int32 Hold = INDEX_NONE;
	double Remaining = 0.0;
};
