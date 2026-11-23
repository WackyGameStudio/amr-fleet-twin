#include "TwinFleetWorkers.h"

#include "TwinLayout.h"

void FTwinWorkerCrowd::Setup(const TArray<FTwinLayoutWorkerRoute>& InRoutes, const FTwinWorkerParams& InParams, int32 Seed)
{
	Params = InParams;
	Routes.Reset();
	Workers.Reset();
	// Own stream: adding workers must not change the order demand of the same seed.
	Random.Initialize(Seed * 7919 + 17);
	for (const FTwinLayoutWorkerRoute& Source : InRoutes)
	{
		if (Source.Points.Num() < 2)
		{
			continue;
		}
		FRoute& Route = Routes.AddDefaulted_GetRef();
		Route.Points = Source.Points;
		Route.bLoop = Source.bLoop;
		if (Route.bLoop)
		{
			Route.Points.Add(Source.Points[0]);
		}
		Route.Speed = Source.Speed;
		Route.PauseSeconds = Source.PauseSeconds;
		Route.bPauseAtPoints = Source.bPauseAtPoints;
		Route.Distance.Add(0.0);
		for (int32 Index = 1; Index < Route.Points.Num(); ++Index)
		{
			Route.Distance.Add(Route.Distance.Last() + FVector2D::Distance(Route.Points[Index - 1], Route.Points[Index]));
		}
		Route.Length = Route.Distance.Last();
	}
	if (Routes.Num() == 0)
	{
		return;
	}
	// Workers sharing a route start spread along it, alternating directions.
	TArray<int32> PerRoute;
	PerRoute.Init(0, Routes.Num());
	for (int32 Index = 0; Index < Params.Count; ++Index)
	{
		++PerRoute[Index % Routes.Num()];
	}
	for (int32 Index = 0; Index < Params.Count; ++Index)
	{
		const int32 RouteIndex = Index % Routes.Num();
		const int32 Slot = Index / Routes.Num();
		const FRoute& Route = Routes[RouteIndex];
		FTwinWorker& Worker = Workers.AddDefaulted_GetRef();
		Worker.Id = Index;
		Worker.Route = RouteIndex;
		Worker.Along = Route.Length * (Slot + Random.FRandRange(0.2, 0.8)) / PerRoute[RouteIndex];
		Worker.Direction = Slot % 2 == 0 ? 1 : -1;
		FVector2D Direction;
		Worker.Position = PointAt(Route, Worker.Along, &Direction);
		Worker.Yaw = FMath::Atan2(Direction.Y * Worker.Direction, Direction.X * Worker.Direction);
	}
}

FVector2D FTwinWorkerCrowd::PointAt(const FRoute& Route, double Along, FVector2D* OutDirection) const
{
	Along = FMath::Clamp(Along, 0.0, Route.Length);
	int32 Segment = 0;
	while (Segment + 2 < Route.Points.Num() && Route.Distance[Segment + 1] < Along)
	{
		++Segment;
	}
	const FVector2D A = Route.Points[Segment];
	const FVector2D B = Route.Points[Segment + 1];
	const double SegmentLength = FMath::Max(Route.Distance[Segment + 1] - Route.Distance[Segment], 1e-9);
	if (OutDirection)
	{
		*OutDirection = (B - A) / SegmentLength;
	}
	return A + (B - A) * ((Along - Route.Distance[Segment]) / SegmentLength);
}

double FTwinWorkerCrowd::NextStop(const FRoute& Route, double Along, int32 Direction) const
{
	if (!Route.bPauseAtPoints)
	{
		return Direction > 0 ? Route.Length : 0.0;
	}
	if (Direction > 0)
	{
		for (const double Distance : Route.Distance)
		{
			if (Distance > Along + 1e-6)
			{
				return Distance;
			}
		}
		return Route.Length;
	}
	for (int32 Index = Route.Distance.Num() - 1; Index >= 0; --Index)
	{
		if (Route.Distance[Index] < Along - 1e-6)
		{
			return Route.Distance[Index];
		}
	}
	return 0.0;
}

double FTwinWorkerCrowd::PauseTime(const FRoute& Route)
{
	return FMath::Max(0.0, Route.PauseSeconds * (1.0 + Params.PauseJitter * Random.FRandRange(-1.0, 1.0)));
}

void FTwinWorkerCrowd::Step(double Seconds, TFunctionRef<bool(const FVector2D&, const FVector2D&)> IsBlocked)
{
	for (FTwinWorker& Worker : Workers)
	{
		const FRoute& Route = Routes[Worker.Route];
		Worker.bWalking = false;
		if (Worker.PauseLeft > 0.0)
		{
			Worker.PauseLeft -= Seconds;
			continue;
		}
		const double Stop = NextStop(Route, Worker.Along, Worker.Direction);
		const double Step = FMath::Min(Route.Speed * Seconds, FMath::Abs(Stop - Worker.Along));
		const double NextAlong = Worker.Along + Worker.Direction * Step;
		FVector2D Direction;
		const FVector2D Next = PointAt(Route, NextAlong, &Direction);
		if (IsBlocked(Worker.Position, Next))
		{
			Worker.BlockedSeconds += Seconds;
			if (Worker.BlockedSeconds >= Params.TurnAroundSeconds)
			{
				Worker.Direction = -Worker.Direction;
				Worker.BlockedSeconds = 0.0;
			}
			continue;
		}
		Worker.BlockedSeconds = 0.0;
		Worker.Along = NextAlong;
		Worker.Position = Next;
		Worker.Yaw = FMath::Atan2(Direction.Y * Worker.Direction, Direction.X * Worker.Direction);
		Worker.bWalking = true;
		if (FMath::Abs(Stop - Worker.Along) < 1e-6)
		{
			Worker.PauseLeft = PauseTime(Route);
			const bool bAtEnd = Worker.Along >= Route.Length - 1e-6 || Worker.Along <= 1e-6;
			if (bAtEnd)
			{
				if (Route.bLoop)
				{
					Worker.Along = Worker.Direction > 0 ? 0.0 : Route.Length;
				}
				else
				{
					Worker.Direction = -Worker.Direction;
				}
			}
		}
	}
}
