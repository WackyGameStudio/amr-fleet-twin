#pragma once

#include "CoreMinimal.h"

struct FTwinLayout;
class FTwinFleetGraph;

struct TWINFLEET_API FTwinTrafficSettings
{
	/** Off: robots only follow their paths (no reservations). */
	bool bEnabled = true;
	/** Reserve at least this many nodes ahead of the last passed node. */
	int32 LookaheadNodes = 2;
	/** A passed node is released once the robot centre is this far from it (m). <= 0: footprint diagonal + 0.2 m. */
	double ReleaseDistance = 0.0;
	/** Nodes closer than this exclude each other (m). <= 0: footprint diagonal + 0.2 m. */
	double ConflictDistance = 0.0;
	/** Every robot of a wait cycle must have waited this long before it counts as a deadlock (s). */
	double DeadlockConfirmSeconds = 1.0;
	/** A robot waiting this long outside a cycle is a stall and gets the same resolution (s). */
	double StallSeconds = 120.0;
	/** HybridAmr mode: allow multiple robots to transit free-space waypoints concurrently (only locking corridors/goals). */
	bool bAllowFreeSpaceTransit = false;
};

/** Reservations of one robot. */
struct TWINFLEET_API FTwinTrafficRobot
{
	TArray<int32> Nodes;
	TArray<int32> Corridors;
	/** Robots holding what this robot failed to reserve on its last attempt (sorted, unique). Empty = not blocked. */
	TArray<int32> BlockedBy;
	/** Continuous time stopped at a hold point (s). */
	double WaitSeconds = 0.0;
};

/**
 * Reservation-based traffic control on the layout graph.
 *
 * Resources: nodes (exclusive; nodes closer than ConflictDistance exclude each other) and two-way corridors
 * (single-lane edge chains with a corridor id: rack aisles, dead-end spurs, lane crossings; exclusive, one robot
 * at a time). One-way corridors have no lock: robots may follow each other through them.
 *
 * A robot reserves its path in chunks. A chunk is the next node plus, while that node is the mouth of a two-way
 * corridor the robot is about to enter, everything up to the first node where waiting is safe: a robot never
 * stops in front of a corridor it has not locked, and a crossing or spur is entered only together with its far
 * end. A chunk is all-or-nothing. Chunks are taken until the robot holds LookaheadNodes nodes beyond the last node
 * it passed; the follower must stop on the last reserved node (hold point). Passed nodes are released once the
 * robot is ReleaseDistance away, corridor locks once the robot is out of the corridor and has nothing reserved in it.
 *
 * Deadlocks: a robot that fails a chunk records the holders (wait-for edges). FindCycle reports a cycle among
 * robots that all wait; the fleet resolves it (replan or evacuate one robot). Pure logic, deterministic.
 */
class TWINFLEET_API FTwinTrafficController
{
public:
	void Build(const FTwinLayout& Layout, const FTwinFleetGraph& Graph, const FTwinTrafficSettings& InSettings);
	void SetNumRobots(int32 NumRobots);

	/** Take the node a robot starts on (and the lock of the corridor it stands inside). False if not free. */
	bool Place(int32 Robot, int32 Node);
	/** Place would succeed. */
	bool CanPlace(int32 Robot, int32 Node) const;

	/**
	 * Reserve further along Path (node indices; Path[Passed] = last node passed, Path[Hold] = last reserved).
	 * Returns the new hold index (>= Hold). On a failed chunk, BlockedBy lists the holders; otherwise it is cleared.
	 */
	int32 Advance(int32 Robot, const TArray<int32>& Path, int32 Passed, int32 Hold);

	/** Release nodes behind the robot and locks it no longer needs. */
	void ReleaseBehind(int32 Robot, const FVector2D& Position, const TArray<int32>& Path, int32 Passed, int32 Hold);

	/** Keep only what the robot stands on (before a new path or after arriving). */
	void ReleaseAllBut(int32 Robot, int32 KeepNode, const FVector2D& Position);

	/** Book-keeping per fixed step: accumulate or reset the wait timer. */
	void NoteWaiting(int32 Robot, bool bWaiting, double Seconds);
	void ResetWait(int32 Robot);
	void ClearBlocked(int32 Robot) { Robots[Robot].BlockedBy.Reset(); }

	/** First wait-for cycle (robot ids, in cycle order) among robots that waited >= DeadlockConfirmSeconds. */
	bool FindCycle(TArray<int32>& OutCycle) const;

	/** Nodes the given robots hold plus all interior nodes of corridors they lock. */
	TSet<int32> NodesHeldBy(const TArray<int32>& RobotIds) const;

	/** Two-way corridor of the edge between two adjacent nodes, or INDEX_NONE. */
	int32 CorridorOfArc(int32 From, int32 To) const;
	/** Two-way corridor whose edges are all the edges of this node (aisle pick point, spur end), or INDEX_NONE. */
	int32 InteriorCorridor(int32 Node) const { return NodeInterior.IsValidIndex(Node) ? NodeInterior[Node] : INDEX_NONE; }
	/** True if Path enters a two-way corridor at From (From -> To is a corridor edge and From is not inside it). */
	bool IsMouth(int32 From, int32 To) const;
	const TArray<int32>& CorridorInteriors(int32 Corridor) const { return Interiors[Corridor]; }
	const TArray<int32>& CorridorNodes(int32 Corridor) const { return Members[Corridor]; }

	int32 NodeOwner(int32 Node) const { return NodeOwners.IsValidIndex(Node) ? NodeOwners[Node] : INDEX_NONE; }
	int32 CorridorOwner(int32 Corridor) const { return CorridorOwners.IsValidIndex(Corridor) ? CorridorOwners[Corridor] : INDEX_NONE; }
	int32 NumCorridors() const { return CorridorNames.Num(); }
	const FString& CorridorName(int32 Corridor) const { return CorridorNames[Corridor]; }
	const FTwinTrafficRobot& GetRobot(int32 Robot) const { return Robots[Robot]; }
	const FTwinTrafficSettings& GetSettings() const { return Settings; }
	bool IsEnabled() const { return Settings.bEnabled; }

private:
	static uint64 PairKey(int32 A, int32 B) { return (static_cast<uint64>(FMath::Min(A, B)) << 32) | static_cast<uint32>(FMath::Max(A, B)); }
	void CollectNodeBlockers(int32 Robot, int32 Node, TArray<int32>& OutBlockers) const;
	void TakeNode(int32 Robot, int32 Node);
	void TakeCorridor(int32 Robot, int32 Corridor);
	void DropNode(int32 Robot, int32 Node);
	void DropCorridor(int32 Robot, int32 Corridor);

	FTwinTrafficSettings Settings;
	TArray<FVector2D> Positions;
	TArray<TArray<int32>> NodeConflicts;
	TArray<int32> NodeOwners;
	TArray<int32> NodeInterior;
	TArray<FString> CorridorNames;
	TArray<TArray<int32>> Interiors;
	TArray<TArray<int32>> Members;
	TArray<int32> CorridorOwners;
	TMap<uint64, int32> ArcCorridor;
	TSet<int32> FreeSpaceTransitNodes;
	TArray<FTwinTrafficRobot> Robots;
};
