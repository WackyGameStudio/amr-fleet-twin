#pragma once

#include "CoreMinimal.h"

struct FTwinLayout;

/** Directed arc of the travel graph (one per allowed direction of a layout edge). */
struct TWINFLEET_API FTwinGraphArc
{
	int32 From = INDEX_NONE;
	int32 To = INDEX_NONE;
	int32 Edge = INDEX_NONE;
	double Length = 0.0;
	/** Effective speed limit on this arc (m/s): min of nominal speed, edge limit and speed-limit sectors. */
	double SpeedLimit = 0.0;
};

struct TWINFLEET_API FTwinGraphSettings
{
	/** Robot top speed used for travel times (m/s). */
	double NominalSpeed = 1.2;
	/** Travel-time penalty per radian of heading change at a node (s/rad). Default: 1 s per 90 deg turn. */
	double TurnSecondsPerRad = 2.0 / UE_DOUBLE_PI;
};

/**
 * Travel graph built from a layout. Edges inside forbidden sectors are dropped, one-way edges keep one direction,
 * speed-limit sectors lower the arc speed. A* minimises travel time including a turn penalty (search state =
 * node + incoming arc, so the penalty is exact).
 */
class TWINFLEET_API FTwinFleetGraph
{
public:
	void Build(const FTwinLayout& Layout, const FTwinGraphSettings& InSettings = FTwinGraphSettings());

	/**
	 * Fastest path as a node sequence (From first, To last). Nodes in BlockedNodes are not entered (From and To are
	 * always allowed). Returns false if To is unreachable.
	 */
	bool FindPath(int32 From, int32 To, TArray<int32>& OutNodes, double* OutSeconds = nullptr, const TSet<int32>* BlockedNodes = nullptr,
		const TMap<int32, double>* EdgePenalties = nullptr, const TSet<int32>* BlockedEdges = nullptr) const;

	/** Travel times without turn penalty from From to every node (Dijkstra), not entering Blocked nodes. Unreachable = max. */
	void TravelTimes(int32 From, TArray<double>& OutSeconds, const TSet<int32>* BlockedNodes = nullptr) const;

	/** Travel time of a node sequence with the same cost model as FindPath (s). Infinite if not traversable. */
	double PathSeconds(const TArray<int32>& Nodes) const;

	/** Arc from A to B, or nullptr. */
	const FTwinGraphArc* FindArc(int32 A, int32 B) const;

	int32 NearestNode(const FVector2D& Position) const;

	const TArray<FVector2D>& GetPositions() const { return Positions; }
	const TArray<FTwinGraphArc>& GetArcs() const { return Arcs; }
	const TArray<int32>& GetOutArcs(int32 Node) const { return OutArcs[Node]; }
	int32 NumNodes() const { return Positions.Num(); }
	int32 NumDroppedEdges() const { return DroppedEdges; }
	const FTwinGraphSettings& GetSettings() const { return Settings; }

private:
	double TurnSeconds(int32 InArc, int32 OutArc) const;

	FTwinGraphSettings Settings;
	TArray<FVector2D> Positions;
	TArray<FTwinGraphArc> Arcs;
	TArray<TArray<int32>> OutArcs;
	int32 DroppedEdges = 0;
};
