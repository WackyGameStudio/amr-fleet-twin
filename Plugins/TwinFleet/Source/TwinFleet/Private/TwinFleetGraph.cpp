#include "TwinFleetGraph.h"

#include "Algo/Reverse.h"
#include "TwinLayout.h"

namespace
{
	double Heading(const FVector2D& From, const FVector2D& To)
	{
		return FMath::Atan2(To.Y - From.Y, To.X - From.X);
	}

	double AngleBetween(double A, double B)
	{
		double Delta = FMath::Fmod(B - A + UE_DOUBLE_PI, 2.0 * UE_DOUBLE_PI);
		if (Delta < 0.0)
		{
			Delta += 2.0 * UE_DOUBLE_PI;
		}
		return FMath::Abs(Delta - UE_DOUBLE_PI);
	}
}

void FTwinFleetGraph::Build(const FTwinLayout& Layout, const FTwinGraphSettings& InSettings)
{
	Settings = InSettings;
	Positions.Reset();
	Arcs.Reset();
	OutArcs.Reset();
	DroppedEdges = 0;

	for (const FTwinLayoutNode& Node : Layout.Nodes)
	{
		Positions.Add(Node.Position);
	}
	OutArcs.SetNum(Positions.Num());

	for (int32 EdgeIndex = 0; EdgeIndex < Layout.Edges.Num(); ++EdgeIndex)
	{
		const FTwinLayoutEdge& Edge = Layout.Edges[EdgeIndex];
		const FVector2D A = Positions[Edge.A];
		const FVector2D B = Positions[Edge.B];
		const FVector2D Mid = 0.5 * (A + B);

		bool bForbidden = false;
		double Speed = Settings.NominalSpeed;
		if (Edge.SpeedLimit > 0.0)
		{
			Speed = FMath::Min(Speed, Edge.SpeedLimit);
		}
		for (const FTwinLayoutSector& Sector : Layout.Sectors)
		{
			const bool bTouches = Sector.Contains(A) || Sector.Contains(B) || Sector.Contains(Mid);
			if (!bTouches)
			{
				continue;
			}
			if (Sector.Kind == TEXT("forbidden"))
			{
				bForbidden = true;
			}
			else if (Sector.Kind == TEXT("speed_limit"))
			{
				Speed = FMath::Min(Speed, Sector.SpeedLimit);
			}
		}
		if (bForbidden)
		{
			++DroppedEdges;
			continue;
		}

		auto AddArc = [this, EdgeIndex, Speed](int32 From, int32 To)
		{
			FTwinGraphArc Arc;
			Arc.From = From;
			Arc.To = To;
			Arc.Edge = EdgeIndex;
			Arc.Length = FVector2D::Distance(Positions[From], Positions[To]);
			Arc.SpeedLimit = FMath::Max(Speed, 0.05);
			OutArcs[From].Add(Arcs.Add(Arc));
		};
		AddArc(Edge.A, Edge.B);
		if (!Edge.bOneWay)
		{
			AddArc(Edge.B, Edge.A);
		}
	}
}

double FTwinFleetGraph::TurnSeconds(int32 InArc, int32 OutArc) const
{
	if (InArc == INDEX_NONE)
	{
		return 0.0;
	}
	const FTwinGraphArc& In = Arcs[InArc];
	const FTwinGraphArc& Out = Arcs[OutArc];
	const double Turn = AngleBetween(Heading(Positions[In.From], Positions[In.To]), Heading(Positions[Out.From], Positions[Out.To]));
	return Turn * Settings.TurnSecondsPerRad;
}

bool FTwinFleetGraph::FindPath(int32 From, int32 To, TArray<int32>& OutNodes, double* OutSeconds, const TSet<int32>* BlockedNodes,
	const TMap<int32, double>* EdgePenalties, const TSet<int32>* BlockedEdges) const
{
	OutNodes.Reset();
	if (!Positions.IsValidIndex(From) || !Positions.IsValidIndex(To))
	{
		return false;
	}
	if (From == To)
	{
		OutNodes.Add(From);
		if (OutSeconds)
		{
			*OutSeconds = 0.0;
		}
		return true;
	}

	// Search state = arc just traversed (the start is a virtual state with no incoming arc).
	const int32 StartState = Arcs.Num();
	TArray<double> Cost;
	TArray<int32> Parent;
	TArray<bool> Closed;
	Cost.Init(TNumericLimits<double>::Max(), Arcs.Num() + 1);
	Parent.Init(INDEX_NONE, Arcs.Num() + 1);
	Closed.Init(false, Arcs.Num() + 1);

	const double MaxSpeed = FMath::Max(Settings.NominalSpeed, 0.05);
	auto Heuristic = [this, To, MaxSpeed](int32 Node) { return FVector2D::Distance(Positions[Node], Positions[To]) / MaxSpeed; };

	struct FOpen
	{
		double F;
		int32 State;
		bool operator<(const FOpen& Other) const { return F < Other.F; }
	};
	TArray<FOpen> Open;
	Cost[StartState] = 0.0;
	Open.HeapPush({Heuristic(From), StartState});

	int32 GoalState = INDEX_NONE;
	while (Open.Num() > 0)
	{
		FOpen Top;
		Open.HeapPop(Top);
		if (Closed[Top.State])
		{
			continue;
		}
		Closed[Top.State] = true;
		const int32 Node = Top.State == StartState ? From : Arcs[Top.State].To;
		if (Node == To)
		{
			GoalState = Top.State;
			break;
		}
		const int32 InArc = Top.State == StartState ? INDEX_NONE : Top.State;
		for (const int32 ArcIndex : OutArcs[Node])
		{
			const FTwinGraphArc& Arc = Arcs[ArcIndex];
			if ((BlockedNodes && Arc.To != To && BlockedNodes->Contains(Arc.To)) || (BlockedEdges && BlockedEdges->Contains(Arc.Edge)))
			{
				continue;
			}
			const double* Extra = EdgePenalties ? EdgePenalties->Find(Arc.Edge) : nullptr;
			const double NewCost = Cost[Top.State] + Arc.Length / Arc.SpeedLimit + TurnSeconds(InArc, ArcIndex) + (Extra ? *Extra : 0.0);
			if (NewCost < Cost[ArcIndex])
			{
				Cost[ArcIndex] = NewCost;
				Parent[ArcIndex] = Top.State;
				Open.HeapPush({NewCost + Heuristic(Arc.To), ArcIndex});
			}
		}
	}
	if (GoalState == INDEX_NONE)
	{
		return false;
	}

	for (int32 State = GoalState; State != StartState; State = Parent[State])
	{
		OutNodes.Add(Arcs[State].To);
	}
	OutNodes.Add(From);
	Algo::Reverse(OutNodes);
	if (OutSeconds)
	{
		*OutSeconds = Cost[GoalState];
	}
	return true;
}

void FTwinFleetGraph::TravelTimes(int32 From, TArray<double>& OutSeconds, const TSet<int32>* BlockedNodes) const
{
	OutSeconds.Init(TNumericLimits<double>::Max(), Positions.Num());
	if (!Positions.IsValidIndex(From))
	{
		return;
	}
	struct FOpen
	{
		double Seconds;
		int32 Node;
		bool operator<(const FOpen& Other) const { return Seconds < Other.Seconds || (Seconds == Other.Seconds && Node < Other.Node); }
	};
	TArray<FOpen> Open;
	OutSeconds[From] = 0.0;
	Open.HeapPush({0.0, From});
	while (Open.Num() > 0)
	{
		FOpen Top;
		Open.HeapPop(Top);
		if (Top.Seconds > OutSeconds[Top.Node])
		{
			continue;
		}
		for (const int32 ArcIndex : OutArcs[Top.Node])
		{
			const FTwinGraphArc& Arc = Arcs[ArcIndex];
			if (BlockedNodes && BlockedNodes->Contains(Arc.To))
			{
				continue;
			}
			const double Seconds = Top.Seconds + Arc.Length / Arc.SpeedLimit;
			if (Seconds < OutSeconds[Arc.To])
			{
				OutSeconds[Arc.To] = Seconds;
				Open.HeapPush({Seconds, Arc.To});
			}
		}
	}
}

double FTwinFleetGraph::PathSeconds(const TArray<int32>& Nodes) const
{
	double Seconds = 0.0;
	int32 PrevArc = INDEX_NONE;
	for (int32 Index = 0; Index + 1 < Nodes.Num(); ++Index)
	{
		const FTwinGraphArc* Arc = FindArc(Nodes[Index], Nodes[Index + 1]);
		if (!Arc)
		{
			return TNumericLimits<double>::Max();
		}
		const int32 ArcIndex = static_cast<int32>(Arc - Arcs.GetData());
		Seconds += Arc->Length / Arc->SpeedLimit + TurnSeconds(PrevArc, ArcIndex);
		PrevArc = ArcIndex;
	}
	return Seconds;
}

const FTwinGraphArc* FTwinFleetGraph::FindArc(int32 A, int32 B) const
{
	if (!OutArcs.IsValidIndex(A))
	{
		return nullptr;
	}
	for (const int32 ArcIndex : OutArcs[A])
	{
		if (Arcs[ArcIndex].To == B)
		{
			return &Arcs[ArcIndex];
		}
	}
	return nullptr;
}

int32 FTwinFleetGraph::NearestNode(const FVector2D& Position) const
{
	int32 Best = INDEX_NONE;
	double BestDistance = TNumericLimits<double>::Max();
	for (int32 Index = 0; Index < Positions.Num(); ++Index)
	{
		const double Distance = FVector2D::DistSquared(Position, Positions[Index]);
		if (Distance < BestDistance)
		{
			BestDistance = Distance;
			Best = Index;
		}
	}
	return Best;
}
