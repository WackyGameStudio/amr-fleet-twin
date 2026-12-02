#include "TwinTrafficController.h"

#include "TwinFleetGraph.h"
#include "TwinLayout.h"

void FTwinTrafficController::Build(const FTwinLayout& Layout, const FTwinFleetGraph& Graph, const FTwinTrafficSettings& InSettings)
{
	Settings = InSettings;
	Positions = Graph.GetPositions();
	const int32 NumNodes = Positions.Num();

	NodeConflicts.Reset();
	NodeConflicts.SetNum(NumNodes);
	for (int32 A = 0; A < NumNodes; ++A)
	{
		for (int32 B = A + 1; B < NumNodes; ++B)
		{
			if (FVector2D::Distance(Positions[A], Positions[B]) < Settings.ConflictDistance)
			{
				NodeConflicts[A].Add(B);
				NodeConflicts[B].Add(A);
			}
		}
	}

	// Two-way corridors from the layout edges (one-way corridors need no lock). Edges dropped from the graph
	// (forbidden sectors) still count for the corridor shape, which is harmless: they are never travelled.
	CorridorNames.Reset();
	Interiors.Reset();
	Members.Reset();
	ArcCorridor.Reset();
	TMap<FString, int32> CorridorIndex;
	TArray<int32> IncidentEdges;
	IncidentEdges.Init(0, NumNodes);
	TArray<TMap<int32, int32>> IncidentPerCorridor;
	for (const FTwinLayoutEdge& Edge : Layout.Edges)
	{
		++IncidentEdges[Edge.A];
		++IncidentEdges[Edge.B];
		if (Edge.Corridor.IsEmpty() || Edge.bOneWay)
		{
			continue;
		}
		int32* Found = CorridorIndex.Find(Edge.Corridor);
		const int32 Corridor = Found ? *Found : CorridorNames.Add(Edge.Corridor);
		if (!Found)
		{
			CorridorIndex.Add(Edge.Corridor, Corridor);
			Interiors.AddDefaulted();
			Members.AddDefaulted();
			IncidentPerCorridor.AddDefaulted();
		}
		ArcCorridor.Add(PairKey(Edge.A, Edge.B), Corridor);
		Members[Corridor].AddUnique(Edge.A);
		Members[Corridor].AddUnique(Edge.B);
		IncidentPerCorridor[Corridor].FindOrAdd(Edge.A) += 1;
		IncidentPerCorridor[Corridor].FindOrAdd(Edge.B) += 1;
	}
	NodeInterior.Init(INDEX_NONE, NumNodes);
	for (int32 Corridor = 0; Corridor < CorridorNames.Num(); ++Corridor)
	{
		for (const TPair<int32, int32>& Pair : IncidentPerCorridor[Corridor])
		{
			if (Pair.Value == IncidentEdges[Pair.Key])
			{
				NodeInterior[Pair.Key] = Corridor;
				Interiors[Corridor].Add(Pair.Key);
			}
		}
		Interiors[Corridor].Sort();
		Members[Corridor].Sort();
	}

	NodeOwners.Init(INDEX_NONE, NumNodes);
	CorridorOwners.Init(INDEX_NONE, CorridorNames.Num());
	FreeSpaceTransitNodes.Reset();
	TArray<bool> NodeIncidentStrict;
	NodeIncidentStrict.Init(false, NumNodes);
	for (const FTwinLayoutEdge& Edge : Layout.Edges)
	{
		if (Edge.CorridorTolerance < 0.8)
		{
			NodeIncidentStrict[Edge.A] = true;
			NodeIncidentStrict[Edge.B] = true;
		}
	}
	for (int32 NodeIdx = 0; NodeIdx < NumNodes; ++NodeIdx)
	{
		if (Layout.Nodes[NodeIdx].Kind == TEXT("waypoint") && NodeInterior[NodeIdx] == INDEX_NONE
			&& (Layout.IsInFreeSpace(Positions[NodeIdx]) || !NodeIncidentStrict[NodeIdx]))
		{
			FreeSpaceTransitNodes.Add(NodeIdx);
		}
	}
	Robots.Reset();
}

void FTwinTrafficController::SetNumRobots(int32 NumRobots)
{
	Robots.SetNum(NumRobots);
}

int32 FTwinTrafficController::CorridorOfArc(int32 From, int32 To) const
{
	const int32* Found = ArcCorridor.Find(PairKey(From, To));
	return Found ? *Found : INDEX_NONE;
}

bool FTwinTrafficController::IsMouth(int32 From, int32 To) const
{
	const int32 Corridor = CorridorOfArc(From, To);
	return Corridor != INDEX_NONE && NodeInterior[From] != Corridor;
}

void FTwinTrafficController::CollectNodeBlockers(int32 Robot, int32 Node, TArray<int32>& OutBlockers) const
{
	auto Check = [&](int32 Other)
	{
		const int32 Owner = NodeOwners[Other];
		if (Owner != INDEX_NONE && Owner != Robot)
		{
			OutBlockers.AddUnique(Owner);
		}
	};
	Check(Node);
	for (const int32 Other : NodeConflicts[Node])
	{
		Check(Other);
	}
}

void FTwinTrafficController::TakeNode(int32 Robot, int32 Node)
{
	if (NodeOwners[Node] != Robot)
	{
		NodeOwners[Node] = Robot;
		Robots[Robot].Nodes.Add(Node);
	}
}

void FTwinTrafficController::TakeCorridor(int32 Robot, int32 Corridor)
{
	if (CorridorOwners[Corridor] != Robot)
	{
		CorridorOwners[Corridor] = Robot;
		Robots[Robot].Corridors.Add(Corridor);
	}
}

void FTwinTrafficController::DropNode(int32 Robot, int32 Node)
{
	if (NodeOwners[Node] == Robot)
	{
		NodeOwners[Node] = INDEX_NONE;
	}
	Robots[Robot].Nodes.Remove(Node);
}

void FTwinTrafficController::DropCorridor(int32 Robot, int32 Corridor)
{
	if (CorridorOwners[Corridor] == Robot)
	{
		CorridorOwners[Corridor] = INDEX_NONE;
	}
	Robots[Robot].Corridors.Remove(Corridor);
}

bool FTwinTrafficController::CanPlace(int32 Robot, int32 Node) const
{
	if (!Settings.bEnabled)
	{
		return true;
	}
	TArray<int32> Blockers;
	CollectNodeBlockers(Robot, Node, Blockers);
	const int32 Corridor = NodeInterior[Node];
	return Blockers.Num() == 0 && (Corridor == INDEX_NONE || CorridorOwners[Corridor] == INDEX_NONE || CorridorOwners[Corridor] == Robot);
}

bool FTwinTrafficController::Place(int32 Robot, int32 Node)
{
	if (!Settings.bEnabled)
	{
		return true;
	}
	if (!CanPlace(Robot, Node))
	{
		return false;
	}
	const int32 Corridor = NodeInterior[Node];
	TakeNode(Robot, Node);
	if (Corridor != INDEX_NONE)
	{
		TakeCorridor(Robot, Corridor);
	}
	return true;
}

int32 FTwinTrafficController::Advance(int32 Robot, const TArray<int32>& Path, int32 Passed, int32 Hold)
{
	FTwinTrafficRobot& State = Robots[Robot];
	const int32 Last = Path.Num() - 1;
	if (!Settings.bEnabled)
	{
		State.BlockedBy.Reset();
		return Last;
	}
	TArray<int32> Blockers;
	while (Hold < Last && Hold - Passed < Settings.LookaheadNodes)
	{
		// Chunk Hold+1 .. End: never end in the mouth of a two-way corridor (a crossing or spur is taken with its far end,
		// an aisle with its first node inside).
		int32 End = Hold + 1;
		while (End < Last && IsMouth(Path[End], Path[End + 1]))
		{
			++End;
		}
		Blockers.Reset();
		for (int32 Index = Hold + 1; Index <= End; ++Index)
		{
			const bool bSkipTransitNode = Settings.bAllowFreeSpaceTransit && Index < Last && FreeSpaceTransitNodes.Contains(Path[Index]);
			if (!bSkipTransitNode)
			{
				CollectNodeBlockers(Robot, Path[Index], Blockers);
			}
			const int32 Corridor = CorridorOfArc(Path[Index - 1], Path[Index]);
			if (Corridor != INDEX_NONE && CorridorOwners[Corridor] != INDEX_NONE && CorridorOwners[Corridor] != Robot)
			{
				Blockers.AddUnique(CorridorOwners[Corridor]);
			}
		}
		if (Blockers.Num() > 0)
		{
			Blockers.Sort();
			State.BlockedBy = Blockers;
			return Hold;
		}
		for (int32 Index = Hold + 1; Index <= End; ++Index)
		{
			const bool bSkipTransitNode = Settings.bAllowFreeSpaceTransit && Index < Last && FreeSpaceTransitNodes.Contains(Path[Index]);
			if (!bSkipTransitNode)
			{
				TakeNode(Robot, Path[Index]);
			}
			const int32 Corridor = CorridorOfArc(Path[Index - 1], Path[Index]);
			if (Corridor != INDEX_NONE)
			{
				TakeCorridor(Robot, Corridor);
			}
		}
		Hold = End;
	}
	State.BlockedBy.Reset();
	return Hold;
}

void FTwinTrafficController::ReleaseBehind(int32 Robot, const FVector2D& Position, const TArray<int32>& Path, int32 Passed, int32 Hold)
{
	if (!Settings.bEnabled)
	{
		return;
	}
	FTwinTrafficRobot& State = Robots[Robot];
	const int32 Last = Path.Num() - 1;
	auto IsAhead = [&](int32 Node)
	{
		for (int32 Index = Passed + 1; Index <= FMath::Min(Hold, Last); ++Index)
		{
			if (Path[Index] == Node)
			{
				return true;
			}
		}
		return false;
	};
	for (int32 Index = State.Nodes.Num() - 1; Index >= 0; --Index)
	{
		const int32 Node = State.Nodes[Index];
		if (!IsAhead(Node) && FVector2D::Distance(Position, Positions[Node]) > Settings.ReleaseDistance)
		{
			DropNode(Robot, Node);
		}
	}
	for (int32 Index = State.Corridors.Num() - 1; Index >= 0; --Index)
	{
		const int32 Corridor = State.Corridors[Index];
		bool bNeeded = false;
		for (int32 PathIndex = FMath::Max(Passed, 0); PathIndex < FMath::Min(Hold, Last) && !bNeeded; ++PathIndex)
		{
			bNeeded = CorridorOfArc(Path[PathIndex], Path[PathIndex + 1]) == Corridor;
		}
		for (int32 NodeIndex = 0; NodeIndex < State.Nodes.Num() && !bNeeded; ++NodeIndex)
		{
			bNeeded = NodeInterior[State.Nodes[NodeIndex]] == Corridor;
		}
		if (!bNeeded)
		{
			DropCorridor(Robot, Corridor);
		}
	}
}

void FTwinTrafficController::ReleaseAllBut(int32 Robot, int32 KeepNode, const FVector2D& Position)
{
	if (!Settings.bEnabled)
	{
		return;
	}
	ReleaseBehind(Robot, Position, TArray<int32>{KeepNode}, 0, 0);
	// The node it stands on stays reserved even if the robot is slightly off it.
	if (KeepNode != INDEX_NONE && NodeOwners[KeepNode] == INDEX_NONE)
	{
		TakeNode(Robot, KeepNode);
	}
	Robots[Robot].BlockedBy.Reset();
}

void FTwinTrafficController::NoteWaiting(int32 Robot, bool bWaiting, double Seconds)
{
	FTwinTrafficRobot& State = Robots[Robot];
	State.WaitSeconds = bWaiting ? State.WaitSeconds + Seconds : 0.0;
}

void FTwinTrafficController::ResetWait(int32 Robot)
{
	Robots[Robot].WaitSeconds = 0.0;
}

bool FTwinTrafficController::FindCycle(TArray<int32>& OutCycle) const
{
	OutCycle.Reset();
	const int32 Num = Robots.Num();
	auto Waiting = [this](int32 Robot)
	{
		return Robots[Robot].BlockedBy.Num() > 0 && Robots[Robot].WaitSeconds >= Settings.DeadlockConfirmSeconds;
	};
	// Iterative DFS, colours: 0 new, 1 on stack, 2 done. Deterministic (robot order, sorted BlockedBy).
	TArray<uint8> Colour;
	Colour.Init(0, Num);
	TArray<int32> Stack;
	TArray<int32> NextChild;
	for (int32 Start = 0; Start < Num; ++Start)
	{
		if (Colour[Start] != 0 || !Waiting(Start))
		{
			continue;
		}
		Stack.Reset();
		NextChild.Reset();
		Stack.Add(Start);
		NextChild.Add(0);
		Colour[Start] = 1;
		while (Stack.Num() > 0)
		{
			const int32 Robot = Stack.Last();
			const TArray<int32>& Blockers = Robots[Robot].BlockedBy;
			int32& Child = NextChild.Last();
			if (Child >= Blockers.Num())
			{
				Colour[Robot] = 2;
				Stack.Pop();
				NextChild.Pop();
				continue;
			}
			const int32 Next = Blockers[Child++];
			if (!Robots.IsValidIndex(Next) || !Waiting(Next))
			{
				continue;
			}
			if (Colour[Next] == 1)
			{
				const int32 From = Stack.Find(Next);
				for (int32 Index = From; Index < Stack.Num(); ++Index)
				{
					OutCycle.Add(Stack[Index]);
				}
				return true;
			}
			if (Colour[Next] == 0)
			{
				Colour[Next] = 1;
				Stack.Add(Next);
				NextChild.Add(0);
			}
		}
	}
	return false;
}

TSet<int32> FTwinTrafficController::NodesHeldBy(const TArray<int32>& RobotIds) const
{
	TSet<int32> Result;
	for (const int32 Robot : RobotIds)
	{
		if (!Robots.IsValidIndex(Robot))
		{
			continue;
		}
		for (const int32 Node : Robots[Robot].Nodes)
		{
			Result.Add(Node);
		}
		for (const int32 Corridor : Robots[Robot].Corridors)
		{
			for (const int32 Node : Interiors[Corridor])
			{
				Result.Add(Node);
			}
		}
	}
	return Result;
}
