#include "TwinPathFollower.h"

#include "TwinFrames.h"
#include "TwinJson.h"

namespace
{
	/** Fraction of the deceleration limit used for planning, so the profile has margin against discretisation. */
	constexpr double PlanDecelFraction = 0.8;
	/** Corners gentler than this are not slowed for (deg). */
	constexpr double GentleCornerDeg = 10.0;
	/** Minimum crawl speed while short of a stop point (m/s). */
	constexpr double CreepSpeed = 0.05;

	double ProfileSpeed(double EndSpeed, double Distance, double Decel)
	{
		return FMath::Sqrt(EndSpeed * EndSpeed + 2.0 * Decel * PlanDecelFraction * FMath::Max(Distance, 0.0));
	}
}

void FTwinFollowerParams::ReadJson(FTwinJsonReader& Reader, const TSharedPtr<FJsonObject>& Object, const FString& Where)
{
	Lookahead = Reader.Positive(Object, TEXT("lookahead"), Where, Lookahead);
	RotateInPlaceDeg = Reader.Positive(Object, TEXT("rotate_in_place_deg"), Where, RotateInPlaceDeg);
	GoalTolerance = Reader.Positive(Object, TEXT("goal_tolerance"), Where, GoalTolerance);
	HeadingToleranceDeg = Reader.Positive(Object, TEXT("heading_tolerance_deg"), Where, HeadingToleranceDeg);
	CornerSpeed = Reader.Positive(Object, TEXT("corner_speed"), Where, CornerSpeed);
	YawGain = Reader.Positive(Object, TEXT("yaw_gain"), Where, YawGain);
}

void FTwinPathFollower::SetPath(TArray<FVector2D> InPoints, TArray<double> InSegmentSpeedLimits, TOptional<double> InFinalYaw)
{
	Points = MoveTemp(InPoints);
	SegmentSpeedLimits = MoveTemp(InSegmentSpeedLimits);
	SegmentSpeedLimits.SetNumZeroed(FMath::Max(Points.Num() - 1, 0));
	FinalYaw = InFinalYaw;
	Segment = 0;
	Hold = INDEX_NONE;
	Remaining = 0.0;
	for (int32 Index = 0; Index + 1 < Points.Num(); ++Index)
	{
		Remaining += FVector2D::Distance(Points[Index], Points[Index + 1]);
	}
	if (Points.Num() >= 2)
	{
		Mode = ETwinFollowerMode::Rotate;
	}
	else
	{
		Mode = FinalYaw.IsSet() ? ETwinFollowerMode::FinalRotate : ETwinFollowerMode::Done;
	}
}

void FTwinPathFollower::Clear()
{
	Points.Reset();
	SegmentSpeedLimits.Reset();
	FinalYaw.Reset();
	Mode = ETwinFollowerMode::Idle;
	Segment = 0;
	Hold = INDEX_NONE;
	Remaining = 0.0;
}

bool FTwinPathFollower::IsHeld() const
{
	return (Mode == ETwinFollowerMode::Rotate || Mode == ETwinFollowerMode::Drive) && Hold != INDEX_NONE && Hold <= Segment && Hold < Points.Num() - 1;
}

double FTwinPathFollower::SegmentYaw(int32 SegmentIndex) const
{
	const FVector2D Delta = Points[SegmentIndex + 1] - Points[SegmentIndex];
	return FMath::Atan2(Delta.Y, Delta.X);
}

double FTwinPathFollower::TurnAngleAt(int32 PointIndex) const
{
	if (PointIndex <= 0 || PointIndex >= Points.Num() - 1)
	{
		return 0.0;
	}
	return FMath::Abs(TwinFrames::WrapAngle(SegmentYaw(PointIndex) - SegmentYaw(PointIndex - 1)));
}

bool FTwinPathFollower::IsStopPoint(int32 PointIndex, const FTwinFollowerParams& Params) const
{
	const double ThresholdDeg = Params.bSmoothCorners ? FMath::Max(Params.RotateInPlaceDeg, Params.SmoothRotateThresholdDeg) : Params.RotateInPlaceDeg;
	return PointIndex >= Points.Num() - 1 || PointIndex == Hold || TurnAngleAt(PointIndex) > FMath::DegreesToRadians(ThresholdDeg);
}

int32 FTwinPathFollower::NextStopPoint(int32 FromSegment, const FTwinFollowerParams& Params) const
{
	int32 PointIndex = FromSegment + 1;
	while (!IsStopPoint(PointIndex, Params))
	{
		++PointIndex;
	}
	return PointIndex;
}

double FTwinPathFollower::PathDistance(int32 SegmentIndex, const FVector2D& From, int32 ToPoint) const
{
	const FVector2D A = Points[SegmentIndex];
	const FVector2D B = Points[SegmentIndex + 1];
	const double Length = FVector2D::Distance(A, B);
	const double Along = Length > 1e-9 ? FMath::Clamp(FVector2D::DotProduct(From - A, (B - A) / Length), 0.0, Length) : 0.0;
	double Distance = Length - Along;
	for (int32 Index = SegmentIndex + 1; Index < ToPoint; ++Index)
	{
		Distance += FVector2D::Distance(Points[Index], Points[Index + 1]);
	}
	return Distance;
}

FTwinDiffDriveCommand FTwinPathFollower::Update(const FTwinDiffDriveState& State, const FTwinDiffDriveParams& Dynamics, const FTwinFollowerParams& Params)
{
	FTwinDiffDriveCommand Command;
	const FVector2D Position(State.X, State.Y);
	const double MaxYawRate = Dynamics.MaxYawRate();
	const double HeadingTolerance = FMath::DegreesToRadians(Params.HeadingToleranceDeg);
	const int32 LastPoint = Points.Num() - 1;

	auto RotateToward = [&](double TargetYaw, bool& bAligned)
	{
		const double Error = TwinFrames::WrapAngle(TargetYaw - State.Yaw);
		bAligned = FMath::Abs(Error) < HeadingTolerance;
		FTwinDiffDriveCommand Rotate;
		Rotate.YawRate = bAligned ? 0.0 : FMath::Clamp(Params.YawGain * Error, -MaxYawRate, MaxYawRate);
		return Rotate;
	};

	switch (Mode)
	{
	case ETwinFollowerMode::Idle:
	case ETwinFollowerMode::Done:
		return Command;

	case ETwinFollowerMode::FinalRotate:
	{
		bool bAligned = false;
		Command = RotateToward(FinalYaw.Get(State.Yaw), bAligned);
		if (bAligned)
		{
			Mode = ETwinFollowerMode::Done;
		}
		return Command;
	}

	case ETwinFollowerMode::Rotate:
	{
		bool bAligned = false;
		Command = RotateToward(SegmentYaw(Segment), bAligned);
		if (!bAligned)
		{
			return Command;
		}
		Mode = ETwinFollowerMode::Drive;
		break; // drive in the same update
	}

	case ETwinFollowerMode::Drive:
		break;
	}

	// Waiting for traffic: stay on the hold point (already aligned with the next segment).
	if (Hold != INDEX_NONE && Hold <= Segment)
	{
		Remaining = PathDistance(Segment, Position, LastPoint);
		return FTwinDiffDriveCommand();
	}

	// Advance past gentle waypoints the robot has already passed.
	while (Segment + 1 < LastPoint && !IsStopPoint(Segment + 1, Params))
	{
		const FVector2D A = Points[Segment];
		const FVector2D B = Points[Segment + 1];
		const FVector2D Dir = (B - A).GetSafeNormal();
		if (FVector2D::DotProduct(Position - B, Dir) < 0.0)
		{
			break;
		}
		++Segment;
	}

	const int32 Stop = NextStopPoint(Segment, Params);
	const double StopDistance = PathDistance(Segment, Position, Stop);
	Remaining = PathDistance(Segment, Position, LastPoint);

	// Arrived at the stop point (or slid past it on its final segment).
	const bool bOnStopSegment = Segment + 1 == Stop;
	const bool bPassed = bOnStopSegment && FVector2D::DotProduct(Position - Points[Stop], (Points[Stop] - Points[Segment]).GetSafeNormal()) >= 0.0;
	if (StopDistance <= Params.GoalTolerance || bPassed)
	{
		if (Stop >= LastPoint)
		{
			Mode = FinalYaw.IsSet() ? ETwinFollowerMode::FinalRotate : ETwinFollowerMode::Done;
		}
		else
		{
			Segment = Stop;
			Mode = ETwinFollowerMode::Rotate;
		}
		return FTwinDiffDriveCommand();
	}

	// Lookahead point along the path, never beyond the stop point.
	const double LookDistance = FMath::Min(Params.Lookahead, StopDistance);
	FVector2D Look = Points[Stop];
	{
		double Left = LookDistance;
		const FVector2D A = Points[Segment];
		const FVector2D B = Points[Segment + 1];
		const double Length = FVector2D::Distance(A, B);
		const FVector2D Dir = Length > 1e-9 ? (B - A) / Length : FVector2D::ZeroVector;
		const double Along = FMath::Clamp(FVector2D::DotProduct(Position - A, Dir), 0.0, Length);
		FVector2D Cursor = A + Dir * Along;
		double SegmentLeft = Length - Along;
		int32 Index = Segment;
		while (true)
		{
			if (Left <= SegmentLeft || Index + 1 >= Stop)
			{
				const FVector2D SegDir = (Points[Index + 1] - Points[Index]).GetSafeNormal();
				Look = Cursor + SegDir * FMath::Min(Left, SegmentLeft);
				break;
			}
			Left -= SegmentLeft;
			++Index;
			Cursor = Points[Index];
			SegmentLeft = FVector2D::Distance(Points[Index], Points[Index + 1]);
		}
	}

	const FVector2D ToLook = Look - Position;
	const double LookRange = FMath::Max(ToLook.Size(), 0.05);
	const double Alpha = TwinFrames::WrapAngle(FMath::Atan2(ToLook.Y, ToLook.X) - State.Yaw);

	// Badly misaligned (pushed off the path): stop and turn first.
	if (FMath::Abs(Alpha) > FMath::DegreesToRadians(Params.RotateInPlaceDeg))
	{
		Command.YawRate = FMath::Clamp(Params.YawGain * Alpha, -MaxYawRate, MaxYawRate);
		return Command;
	}

	// Speed: segment limit, slower segments and gentle corners ahead, stopping distance to the stop point.
	auto Limit = [&](int32 SegmentIndex)
	{
		const double SegmentLimit = SegmentSpeedLimits[SegmentIndex];
		return SegmentLimit > 0.0 ? FMath::Min(SegmentLimit, Dynamics.MaxSpeed) : Dynamics.MaxSpeed;
	};
	double Speed = Limit(Segment);
	double DistanceToPoint = PathDistance(Segment, Position, Segment + 1);
	for (int32 PointIndex = Segment + 1; PointIndex < Stop; ++PointIndex)
	{
		Speed = FMath::Min(Speed, ProfileSpeed(Limit(PointIndex), DistanceToPoint, Dynamics.MaxDecel));
		const double TurnRad = TurnAngleAt(PointIndex);
		if (TurnRad > FMath::DegreesToRadians(GentleCornerDeg))
		{
			double TargetCornerSpeed = Params.CornerSpeed;
			if (Params.bSmoothCorners && TurnRad > FMath::DegreesToRadians(Params.RotateInPlaceDeg))
			{
				// Decelerate proportionally more for 90 deg smooth arcs so lateral accel stays bounded.
				const double ApproxCurv = FMath::Max(TurnRad / FMath::Max(Params.Lookahead, 0.5), 0.2);
				TargetCornerSpeed = FMath::Min(TargetCornerSpeed, FMath::Sqrt(Params.MaxLateralAccel / ApproxCurv));
			}
			Speed = FMath::Min(Speed, ProfileSpeed(TargetCornerSpeed, DistanceToPoint, Dynamics.MaxDecel));
		}
		DistanceToPoint += FVector2D::Distance(Points[PointIndex], Points[PointIndex + 1]);
	}
	const double ArrivalSpeed = ProfileSpeed(0.0, StopDistance - 0.5 * Params.GoalTolerance, Dynamics.MaxDecel);
	Speed = FMath::Min(Speed, FMath::Max(ArrivalSpeed, FMath::Min(CreepSpeed, Speed)));
	Speed *= FMath::Max(FMath::Cos(Alpha), 0.0);

	// Pure pursuit: curvature 2 sin(alpha) / L, yaw rate = v * curvature, keep the curvature if the yaw rate saturates.
	const double Curvature = 2.0 * FMath::Sin(Alpha) / LookRange;
	double YawRate = Speed * Curvature;
	if (FMath::Abs(YawRate) > MaxYawRate)
	{
		YawRate = FMath::Sign(YawRate) * MaxYawRate;
		Speed = MaxYawRate / FMath::Abs(Curvature);
	}
	Command.Speed = Speed;
	Command.YawRate = YawRate;
	return Command;
}

bool FTwinPathFollower::ComputeGuidance(const FTwinDiffDriveState& State, const FTwinDiffDriveParams& Dynamics, const FTwinFollowerParams& Params,
	FVector2D& OutTargetPoint, double& OutDesiredSpeed) const
{
	OutTargetPoint = FVector2D::ZeroVector;
	OutDesiredSpeed = 0.0;
	if (Mode != ETwinFollowerMode::Drive || (Hold != INDEX_NONE && Hold <= Segment) || Points.Num() < 2)
	{
		return false;
	}
	const FVector2D Position(State.X, State.Y);
	const int32 Stop = NextStopPoint(Segment, Params);
	const double StopDistance = PathDistance(Segment, Position, Stop);
	if (StopDistance <= Params.GoalTolerance)
	{
		return false;
	}
	const double LookDistance = FMath::Min(FMath::Max(Params.Lookahead * 2.4, 2.0), StopDistance);
	double Left = LookDistance;
	const FVector2D A = Points[Segment];
	const FVector2D B = Points[Segment + 1];
	const double Length = FVector2D::Distance(A, B);
	const FVector2D Dir = Length > 1e-9 ? (B - A) / Length : FVector2D::ZeroVector;
	const double Along = FMath::Clamp(FVector2D::DotProduct(Position - A, Dir), 0.0, Length);
	FVector2D Cursor = A + Dir * Along;
	double SegmentLeft = Length - Along;
	int32 Index = Segment;
	OutTargetPoint = Points[Stop];
	while (true)
	{
		if (Left <= SegmentLeft || Index + 1 >= Stop)
		{
			const FVector2D SegDir = (Points[Index + 1] - Points[Index]).GetSafeNormal();
			OutTargetPoint = Cursor + SegDir * FMath::Min(Left, SegmentLeft);
			break;
		}
		Left -= SegmentLeft;
		++Index;
		Cursor = Points[Index];
		SegmentLeft = FVector2D::Distance(Points[Index], Points[Index + 1]);
	}
	auto Limit = [&](int32 SegmentIndex)
	{
		const double SegmentLimit = SegmentSpeedLimits[SegmentIndex];
		return SegmentLimit > 0.0 ? FMath::Min(SegmentLimit, Dynamics.MaxSpeed) : Dynamics.MaxSpeed;
	};
	double Speed = Limit(Segment);
	const double ArrivalSpeed = ProfileSpeed(0.0, StopDistance - 0.5 * Params.GoalTolerance, Dynamics.MaxDecel);
	Speed = FMath::Min(Speed, FMath::Max(ArrivalSpeed, FMath::Min(CreepSpeed, Speed)));
	OutDesiredSpeed = Speed;
	return true;
}
