#include "TwinLocalAvoidance.h"

#include "TwinFrames.h"
#include "TwinScan2D.h"

namespace
{
	double PointSegmentDistance(const FVector2D& P, const FVector2D& A, const FVector2D& B)
	{
		const FVector2D AB = B - A;
		const double LenSq = AB.SizeSquared();
		if (LenSq < 1e-9)
		{
			return FVector2D::Distance(P, A);
		}
		const double T = FMath::Clamp(FVector2D::DotProduct(P - A, AB) / LenSq, 0.0, 1.0);
		return FVector2D::Distance(P, A + AB * T);
	}

	double BoxClearance(const FVector2D& Point, const FTwinScanObstacle& Box)
	{
		if (Box.Shape == FTwinScanObstacle::EShape::Circle)
		{
			return FVector2D::Distance(Point, Box.Center) - Box.HalfSize.X;
		}
		const FVector2D Rel = Point - Box.Center;
		const double CosY = FMath::Cos(Box.Yaw);
		const double SinY = FMath::Sin(Box.Yaw);
		const double LocalX = Rel.X * CosY + Rel.Y * SinY;
		const double LocalY = -Rel.X * SinY + Rel.Y * CosY;
		const double Dx = FMath::Max(FMath::Abs(LocalX) - Box.HalfSize.X, 0.0);
		const double Dy = FMath::Max(FMath::Abs(LocalY) - Box.HalfSize.Y, 0.0);
		if (Dx == 0.0 && Dy == 0.0)
		{
			return -FMath::Min(Box.HalfSize.X - FMath::Abs(LocalX), Box.HalfSize.Y - FMath::Abs(LocalY));
		}
		return FMath::Sqrt(Dx * Dx + Dy * Dy);
	}

	bool HitsAnyBox(const FVector2D& Point, double Margin, const TArray<FTwinScanObstacle>* StaticBoxes)
	{
		if (!StaticBoxes)
		{
			return false;
		}
		for (const FTwinScanObstacle& Obs : *StaticBoxes)
		{
			if (Obs.Shape == FTwinScanObstacle::EShape::Circle)
			{
				continue;
			}
			if (BoxClearance(Point, Obs) < Margin)
			{
				return true;
			}
		}
		return false;
	}
}

void FTwinLocalAvoidance::ComputeCommand(const FTwinLocalAvoidanceInput& In, FTwinLocalAvoidanceOutput& Out)
{
	Out = FTwinLocalAvoidanceOutput();
	const FVector2D Pos(In.State.X, In.State.Y);
	const double SelfRadius = 0.5 * FMath::Sqrt(In.RobotLength * In.RobotLength + In.RobotWidth * In.RobotWidth) + 0.06;
	const double StaticMargin = 0.5 * FMath::Max(In.RobotLength, In.RobotWidth) + 0.08;
	const double MaxYawRate = In.Dynamics.MaxYawRate();

	// If intermediate TargetPoint lies directly inside a static/dynamic box while we have lateral detour tolerance,
	// project TargetPoint forward along the lane direction past the obstruction so the robot clears around it smoothly.
	FVector2D EffectiveTarget = In.TargetPoint;
	if (In.StaticBoxes && In.AllowedLateralDeviation >= 0.8)
	{
		const FVector2D LaneDir = (In.LaneB - In.LaneA).GetSafeNormal();
		if (!LaneDir.IsNearlyZero())
		{
			for (int32 PushStep = 0; PushStep < 4 && HitsAnyBox(EffectiveTarget, StaticMargin * 0.6, In.StaticBoxes); ++PushStep)
			{
				EffectiveTarget += LaneDir * 0.75;
			}
		}
	}

	const FVector2D ToTarget = EffectiveTarget - Pos;
	const double DistToTarget = ToTarget.Size();
	if (DistToTarget < 1e-4 || In.DesiredSpeed <= 1e-4)
	{
		return;
	}
	const FVector2D PrefDir = ToTarget / DistToTarget;
	const FVector2D VPref = PrefDir * In.DesiredSpeed;
	Out.PreferredVelocity = VPref;
	Out.AvoidVelocity = VPref;

	// 1) Check whether any moving agent or static/dynamic box interferes along the nominal forward horizon.
	bool bNeedAvoid = false;
	FVector2D VStar = VPref;

	if (In.MovingAgents)
	{
		for (const FTwinAvoidAgent& Agent : *In.MovingAgents)
		{
			if (Agent.Id == In.SelfId)
			{
				continue;
			}
			const FVector2D RelPos = Agent.Position - Pos;
			const double Dist = RelPos.Size();
			if (Dist > 4.5)
			{
				continue;
			}
			const double CombRadius = SelfRadius + Agent.Radius + (Agent.bNonCooperating ? 0.30 : 0.22);
			const FVector2D RelVel = VPref - Agent.Velocity;
			const double RelVelSq = RelVel.SizeSquared();
			double Tau = 0.0;
			if (RelVelSq > 1e-6)
			{
				Tau = FMath::Clamp(FVector2D::DotProduct(RelPos, RelVel) / RelVelSq, 0.0, 2.8);
			}
			const FVector2D ClosestVec = RelPos - RelVel * Tau;
			const double ClosestDist = ClosestVec.Size();
			if (Dist < CombRadius + 0.35 || ClosestDist < CombRadius)
			{
				bNeedAvoid = true;
				// Right-hand side rule perpendicular to approach vector: two head-on AMRs choose opposite sides smoothly.
				const FVector2D Axis = Dist > 1e-4 ? (RelPos / Dist) : PrefDir;
				const FVector2D RightPerp(Axis.Y, -Axis.X);
				// Positive dot with V_rel chooses side cleanly; for near head-on keep right (+RightPerp).
				double Side = FVector2D::DotProduct(ClosestVec, RightPerp);
				if (FMath::Abs(Side) < 0.15)
				{
					Side = 1.0;
				}
				else
				{
					Side = Side >= 0.0 ? -1.0 : 1.0;
					// If nearly colinear head-on, force deterministic right pass.
					if (FMath::Abs(Axis.X * PrefDir.Y - Axis.Y * PrefDir.X) < 0.25 && FVector2D::DotProduct(Axis, PrefDir) > 0.5)
					{
						Side = 1.0;
					}
				}
				const double Penetration = FMath::Max(CombRadius - ClosestDist, 0.15);
				const double Share = Agent.bNonCooperating ? 1.0 : 0.6;
				const FVector2D Push = (RightPerp * Side * 1.15 - Axis * 0.25).GetSafeNormal();
				VStar += Push * (Share * Penetration * 1.8);
			}
		}
	}

	if (In.StaticBoxes)
	{
		const FVector2D CheckNear = Pos + PrefDir * FMath::Min(DistToTarget, 1.35);
		const FVector2D CheckMid = Pos + PrefDir * FMath::Min(DistToTarget, 0.65);
		const FVector2D LeftPerp(-PrefDir.Y, PrefDir.X);
		for (const FTwinScanObstacle& Obs : *In.StaticBoxes)
		{
			if (Obs.Shape == FTwinScanObstacle::EShape::Circle)
			{
				continue;
			}
			const double C1 = BoxClearance(CheckMid, Obs);
			const double C2 = BoxClearance(CheckNear, Obs);
			if (C1 < StaticMargin + 0.12 || C2 < StaticMargin + 0.12)
			{
				bNeedAvoid = true;
				const double LeftClear = BoxClearance(CheckMid + LeftPerp * 1.0, Obs);
				const double RightClear = BoxClearance(CheckMid - LeftPerp * 1.0, Obs);
				const FVector2D Dodge = (LeftClear >= RightClear) ? LeftPerp : -LeftPerp;
				VStar += Dodge * (In.DesiredSpeed * 0.9);
			}
		}
	}

	const double StarSpeed = VStar.Size();
	if (StarSpeed > In.DesiredSpeed)
	{
		VStar *= (In.DesiredSpeed / StarSpeed);
	}
	Out.AvoidVelocity = VStar;
	Out.bAvoiding = bNeedAvoid;

	// If path ahead is clean and we are basically aligned to lane, hand control straight back to Pure Pursuit caller.
	const double NominalAlpha = TwinFrames::WrapAngle(FMath::Atan2(PrefDir.Y, PrefDir.X) - In.State.Yaw);
	if (!bNeedAvoid && PointSegmentDistance(Pos, In.LaneA, In.LaneB) < 0.15)
	{
		const double Look = FMath::Clamp(In.DesiredSpeed * 0.9, 0.45, 1.4);
		double Speed = In.DesiredSpeed * FMath::Max(FMath::Cos(NominalAlpha), 0.15);
		const double Curv = 2.0 * FMath::Sin(NominalAlpha) / FMath::Max(DistToTarget, Look);
		double Yaw = FMath::Abs(NominalAlpha) > FMath::DegreesToRadians(115.0)
			? FMath::Clamp(2.5 * NominalAlpha, -MaxYawRate, MaxYawRate)
			: Speed * Curv;
		if (FMath::Abs(NominalAlpha) > FMath::DegreesToRadians(115.0))
		{
			Speed = 0.0;
		}
		else if (FMath::Abs(Yaw) > MaxYawRate)
		{
			Yaw = FMath::Sign(Yaw) * MaxYawRate;
			Speed = MaxYawRate / FMath::Max(FMath::Abs(Curv), 1e-4);
		}
		Out.Command.Speed = Speed;
		Out.Command.YawRate = Yaw;
		return;
	}

	// 2) Deterministic (v, omega) differential-drive rollout & evaluation.
	const double MaxEvalSpeed = FMath::Max(In.Dynamics.MaxSpeed, In.DesiredSpeed);
	const double SpeedLevels[] = {0.0, 0.25 * In.DesiredSpeed, 0.55 * In.DesiredSpeed, 0.80 * In.DesiredSpeed, In.DesiredSpeed};
	constexpr int32 NumYawBins = 15;
	constexpr double Horizon = 0.72;
	constexpr int32 SubSteps = 4;
	const double SubDt = Horizon / SubSteps;

	double BestScore = TNumericLimits<double>::Max();
	FTwinDiffDriveCommand BestCmd;
	bool bFoundSafe = false;

	for (int32 Si = 0; Si < UE_ARRAY_COUNT(SpeedLevels); ++Si)
	{
		const double CandSpeed = FMath::Clamp(SpeedLevels[Si], 0.0, MaxEvalSpeed);
		for (int32 Yi = 0; Yi < NumYawBins; ++Yi)
		{
			const double Frac = -1.0 + 2.0 * static_cast<double>(Yi) / static_cast<double>(NumYawBins - 1);
			const double CandYaw = Frac * MaxYawRate;
			// Skip stationary spin unless we are blocked or strongly misaligned.
			if (CandSpeed < 1e-3 && FMath::Abs(CandYaw) < 1e-3 && !bNeedAvoid)
			{
				continue;
			}

			// Rollout unicycle kinematics deterministically.
			FVector2D P = Pos;
			double Yaw = In.State.Yaw;
			bool bValid = true;
			double MinAgentMargin = 10.0;

			for (int32 K = 1; K <= SubSteps; ++K)
			{
				Yaw = TwinFrames::WrapAngle(Yaw + CandYaw * SubDt);
				P += FVector2D(FMath::Cos(Yaw), FMath::Sin(Yaw)) * (CandSpeed * SubDt);
				if (HitsAnyBox(P, StaticMargin, In.StaticBoxes))
				{
					bValid = false;
					break;
				}
				if (In.AllowedLateralDeviation < 2.8)
				{
					const double LatDev = PointSegmentDistance(P, In.LaneA, In.LaneB);
					if (LatDev > In.AllowedLateralDeviation + 0.30)
					{
						bValid = false;
						break;
					}
				}
				if (In.MovingAgents)
				{
					const double T = SubDt * static_cast<double>(K);
					for (const FTwinAvoidAgent& Agent : *In.MovingAgents)
					{
						if (Agent.Id == In.SelfId)
						{
							continue;
						}
						const FVector2D PredAgent = Agent.Position + Agent.Velocity * T;
						const double Clear = FVector2D::Distance(P, PredAgent) - (SelfRadius + Agent.Radius);
						MinAgentMargin = FMath::Min(MinAgentMargin, Clear);
						if (Clear < (Agent.bNonCooperating ? 0.14 : 0.06))
						{
							bValid = false;
							break;
						}
					}
					if (!bValid)
					{
						break;
					}
				}
			}

			if (!bValid)
			{
				continue;
			}

			const FVector2D CandVel = FVector2D(FMath::Cos(Yaw), FMath::Sin(Yaw)) * CandSpeed;
			const double VelMatchCost = (CandVel - VStar).SizeSquared() * 2.4;
			const double ProgressCost = (FVector2D::Distance(P, EffectiveTarget) - DistToTarget) * 1.4;
			const double LaneCost = PointSegmentDistance(P, In.LaneA, In.LaneB) * (bNeedAvoid ? 0.15 : 0.75);
			const double AgentClearanceCost = MinAgentMargin < 0.6 ? (0.6 - MinAgentMargin) * 4.5 : 0.0;
			const double SmoothCost = FMath::Abs(CandYaw - In.State.YawRate) * 0.12;
			// Gentle bias for slowing slightly rather than stopping dead when obstacle is tight.
			const double StopPenalty = CandSpeed < 0.05 ? 1.8 : 0.0;

			const double TotalCost = VelMatchCost + ProgressCost + LaneCost + AgentClearanceCost + SmoothCost + StopPenalty;
			if (TotalCost < BestScore)
			{
				BestScore = TotalCost;
				BestCmd.Speed = CandSpeed;
				BestCmd.YawRate = CandYaw;
				bFoundSafe = true;
			}
		}
	}

	if (bFoundSafe)
	{
		Out.Command = BestCmd;
	}
	else
	{
		// Safe fallback: slow in-place turn toward VStar if all moving trajectories were tight.
		const double StarAlpha = TwinFrames::WrapAngle(FMath::Atan2(VStar.Y, VStar.X) - In.State.Yaw);
		Out.Command.Speed = 0.0;
		Out.Command.YawRate = FMath::Clamp(2.2 * StarAlpha, -MaxYawRate, MaxYawRate);
	}
}
