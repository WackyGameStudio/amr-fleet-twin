#pragma once

#include "CoreMinimal.h"
#include "Math/RandomStream.h"

struct FTwinLayoutWorkerRoute;

struct TWINFLEET_API FTwinWorkerParams
{
	/** Number of workers; worker i walks route i % routes (layout order). */
	int32 Count = 0;
	/** Body radius (m), as seen by the scanners and used for separation. */
	double Radius = 0.25;
	/** Pauses vary by +- this fraction (seeded), so workers do not walk in lock step. */
	double PauseJitter = 0.5;
	/** A worker that cannot step forward for this long (robot body in the way) turns around (s). */
	double TurnAroundSeconds = 3.0;
};

struct TWINFLEET_API FTwinWorker
{
	int32 Id = INDEX_NONE;
	int32 Route = INDEX_NONE;
	/** Distance along the route polyline (m). */
	double Along = 0.0;
	/** +1 toward the last point, -1 back. */
	int32 Direction = 1;
	double PauseLeft = 0.0;
	double BlockedSeconds = 0.0;
	FVector2D Position = FVector2D::ZeroVector;
	double Yaw = 0.0;
	bool bWalking = false;
};

/**
 * Workers walking the layout's worker routes back and forth (or around, for loop routes), pausing at the route ends
 * or at every point (pause_at "points": pickers stopping at each bay).
 *
 * Workers do not yield to robots (worst case): they keep to their route and timing whatever the robots do. They only
 * avoid walking into a robot body standing in their way, and turn around after TurnAroundSeconds if it stays there.
 * Deterministic for a given seed.
 */
class TWINFLEET_API FTwinWorkerCrowd
{
public:
	void Setup(const TArray<FTwinLayoutWorkerRoute>& InRoutes, const FTwinWorkerParams& InParams, int32 Seed);

	/** Advance all workers; IsBlocked(From, To) says the step would walk into a robot body. */
	void Step(double Seconds, TFunctionRef<bool(const FVector2D&, const FVector2D&)> IsBlocked);

	const TArray<FTwinWorker>& GetWorkers() const { return Workers; }
	const FTwinWorkerParams& GetParams() const { return Params; }
	int32 Num() const { return Workers.Num(); }

private:
	struct FRoute
	{
		TArray<FVector2D> Points;
		/** Cumulative length at each point. */
		TArray<double> Distance;
		double Length = 0.0;
		double Speed = 1.0;
		double PauseSeconds = 0.0;
		bool bLoop = false;
		bool bPauseAtPoints = false;
	};

	FVector2D PointAt(const FRoute& Route, double Along, FVector2D* OutDirection = nullptr) const;
	double NextStop(const FRoute& Route, double Along, int32 Direction) const;
	double PauseTime(const FRoute& Route);

	FTwinWorkerParams Params;
	TArray<FRoute> Routes;
	TArray<FTwinWorker> Workers;
	FRandomStream Random;
};
