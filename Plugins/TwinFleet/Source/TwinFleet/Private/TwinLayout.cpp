#include "TwinLayout.h"

#include "Dom/JsonObject.h"
#include "Misc/FileHelper.h"
#include "TwinJson.h"

namespace
{
	const TCHAR* LayoutFormat = TEXT("amrtwin-layout");
	constexpr int32 LayoutVersion = 1;

	FTwinLayoutBox ReadBox(FTwinJsonReader& R, const TSharedPtr<FJsonObject>& Obj, const FString& Where, const FString& DefaultKind, double DefaultHeight)
	{
		FTwinLayoutBox Box;
		Box.Id = R.String(Obj, TEXT("id"), Where, TEXT(""));
		Box.Kind = R.String(Obj, TEXT("kind"), Where, DefaultKind);
		const TArray<double> Center = R.Numbers(Obj, TEXT("center"), Where, 2);
		const TArray<double> Size = R.Numbers(Obj, TEXT("size"), Where, 2);
		if (Center.Num() == 2)
		{
			Box.Center = FVector2D(Center[0], Center[1]);
		}
		if (Size.Num() == 2)
		{
			Box.Size = FVector2D(Size[0], Size[1]);
			if (Size[0] <= 0.0 || Size[1] <= 0.0)
			{
				R.Error(FTwinJsonReader::Join(Where, TEXT("size")), TEXT("must be > 0"));
			}
		}
		Box.Height = R.Number(Obj, TEXT("height"), Where, DefaultHeight);
		return Box;
	}

	TArray<FVector2D> ReadPoints(FTwinJsonReader& R, const TSharedPtr<FJsonObject>& Obj, const FString& Key, const FString& Where)
	{
		TArray<FVector2D> Points;
		const TArray<TSharedPtr<FJsonValue>> Values = R.Array(Obj, Key, Where);
		for (int32 Index = 0; Index < Values.Num(); ++Index)
		{
			const TArray<TSharedPtr<FJsonValue>>* Pair = nullptr;
			if (!Values[Index]->TryGetArray(Pair) || Pair->Num() != 2)
			{
				R.Error(FString::Printf(TEXT("%s.%s[%d]"), *Where, *Key, Index), TEXT("expected [x, y]"));
				continue;
			}
			Points.Emplace((*Pair)[0]->AsNumber(), (*Pair)[1]->AsNumber());
		}
		return Points;
	}
}

bool FTwinLayoutBox::Contains(const FVector2D& P, double Margin) const
{
	const FVector2D Lo = Min() - FVector2D(Margin), Hi = Max() + FVector2D(Margin);
	return P.X > Lo.X && P.X < Hi.X && P.Y > Lo.Y && P.Y < Hi.Y;
}

bool FTwinLayoutSector::Contains(const FVector2D& P) const
{
	bool bInside = false;
	for (int32 I = 0, J = Polygon.Num() - 1; I < Polygon.Num(); J = I++)
	{
		const FVector2D& A = Polygon[I];
		const FVector2D& B = Polygon[J];
		if ((A.Y > P.Y) != (B.Y > P.Y) && P.X < A.X + (P.Y - A.Y) * (B.X - A.X) / (B.Y - A.Y))
		{
			bInside = !bInside;
		}
	}
	return bInside;
}

FBox2D FTwinLayoutSector::Bounds() const
{
	return FBox2D(Polygon);
}

int32 FTwinLayout::FindNode(const FString& NodeId) const
{
	const int32* Found = NodeIndex.Find(NodeId);
	return Found ? *Found : INDEX_NONE;
}

TArray<int32> FTwinLayout::NodesOfKind(const FString& Kind) const
{
	TArray<int32> Out;
	for (int32 Index = 0; Index < Nodes.Num(); ++Index)
	{
		if (Nodes[Index].Kind == Kind)
		{
			Out.Add(Index);
		}
	}
	return Out;
}

bool FTwinLayout::IsInFreeSpace(const FVector2D& Point) const
{
	for (const FTwinLayoutSector& Sector : Sectors)
	{
		if (Sector.Kind == TEXT("free_space") && Sector.Contains(Point))
		{
			return true;
		}
	}
	return false;
}

bool FTwinLayout::LoadFile(const FString& Path, FTwinLayout& Out, FString& OutErrors)
{
	FString Text;
	if (!FFileHelper::LoadFileToString(Text, *Path))
	{
		OutErrors = FString::Printf(TEXT("%s: cannot read file"), *Path);
		return false;
	}
	if (!Parse(Text, Path, Out, OutErrors))
	{
		return false;
	}
	Out.SourcePath = Path;
	return true;
}

bool FTwinLayout::Parse(const FString& Text, const FString& SourceName, FTwinLayout& Out, FString& OutErrors)
{
	FTwinJsonReader R(SourceName);
	const TSharedPtr<FJsonObject> Root = R.ParseString(Text);
	if (!Root.IsValid())
	{
		OutErrors = R.ErrorSummary();
		return false;
	}
	FTwinLayout L;
	R.Header(Root, LayoutFormat, LayoutVersion);
	L.Id = R.String(Root, TEXT("id"), TEXT("$"));
	L.Description = R.String(Root, TEXT("description"), TEXT("$"), TEXT(""));
	L.Bounds = ReadBox(R, R.Object(Root, TEXT("bounds"), TEXT("$")), TEXT("$.bounds"), TEXT("bounds"), 0.0);
	L.WallHeight = R.Number(Root, TEXT("wall_height"), TEXT("$"), 4.0);

	const TArray<TSharedPtr<FJsonValue>> Walls = R.Array(Root, TEXT("walls"), TEXT("$"), false);
	for (int32 Index = 0; Index < Walls.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.walls[%d]"), Index);
		L.Walls.Add(ReadBox(R, R.AsObject(Walls[Index], Where), Where, TEXT("wall"), L.WallHeight));
	}
	const TArray<TSharedPtr<FJsonValue>> Racks = R.Array(Root, TEXT("racks"), TEXT("$"));
	for (int32 Index = 0; Index < Racks.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.racks[%d]"), Index);
		L.Racks.Add(ReadBox(R, R.AsObject(Racks[Index], Where), Where, TEXT("rack"), 2.5));
	}

	const TArray<TSharedPtr<FJsonValue>> Nodes = R.Array(Root, TEXT("nodes"), TEXT("$"));
	for (int32 Index = 0; Index < Nodes.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.nodes[%d]"), Index);
		const TSharedPtr<FJsonObject> Obj = R.AsObject(Nodes[Index], Where);
		FTwinLayoutNode Node;
		Node.Id = R.String(Obj, TEXT("id"), Where);
		Node.Position = FVector2D(R.Number(Obj, TEXT("x"), Where), R.Number(Obj, TEXT("y"), Where));
		Node.Kind = R.String(Obj, TEXT("kind"), Where, TEXT("waypoint"));
		if (R.Has(Obj, TEXT("heading_deg")))
		{
			Node.HeadingDeg = R.Number(Obj, TEXT("heading_deg"), Where);
		}
		if (L.NodeIndex.Contains(Node.Id))
		{
			R.Error(FTwinJsonReader::Join(Where, TEXT("id")), FString::Printf(TEXT("duplicate '%s'"), *Node.Id));
			continue;
		}
		L.NodeIndex.Add(Node.Id, L.Nodes.Num());
		L.Nodes.Add(MoveTemp(Node));
	}

	auto NodeRef = [&R, &L](const TSharedPtr<FJsonObject>& Obj, const TCHAR* Key, const FString& Where)
	{
		const FString Id = R.String(Obj, Key, Where);
		const int32 Found = L.FindNode(Id);
		if (Found == INDEX_NONE && !Id.IsEmpty())
		{
			R.Error(FTwinJsonReader::Join(Where, Key), FString::Printf(TEXT("unknown node '%s'"), *Id));
		}
		return Found;
	};

	const TArray<TSharedPtr<FJsonValue>> Edges = R.Array(Root, TEXT("edges"), TEXT("$"));
	for (int32 Index = 0; Index < Edges.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.edges[%d]"), Index);
		const TSharedPtr<FJsonObject> Obj = R.AsObject(Edges[Index], Where);
		FTwinLayoutEdge Edge;
		Edge.A = NodeRef(Obj, TEXT("a"), Where);
		Edge.B = NodeRef(Obj, TEXT("b"), Where);
		Edge.bOneWay = R.Bool(Obj, TEXT("oneway"), Where, false);
		const FString Lane = R.String(Obj, TEXT("lane"), Where, TEXT("double"));
		if (Lane != TEXT("double") && Lane != TEXT("single"))
		{
			R.Error(FTwinJsonReader::Join(Where, TEXT("lane")), FString::Printf(TEXT("'%s' is not double or single"), *Lane));
		}
		Edge.bSingleLane = Lane == TEXT("single");
		Edge.Width = R.Number(Obj, TEXT("width"), Where, 3.0);
		Edge.SpeedLimit = R.Number(Obj, TEXT("speed_limit"), Where, 0.0);
		Edge.Corridor = R.String(Obj, TEXT("corridor"), Where, TEXT(""));
		Edge.CorridorTolerance = FMath::Max(R.Number(Obj, TEXT("corridor_tolerance"), Where, 0.0), 0.0);
		if (Edge.A != INDEX_NONE && Edge.A == Edge.B)
		{
			R.Error(Where, TEXT("self loop"));
		}
		L.Edges.Add(MoveTemp(Edge));
	}

	const TArray<TSharedPtr<FJsonValue>> Stations = R.Array(Root, TEXT("stations"), TEXT("$"), false);
	for (int32 Index = 0; Index < Stations.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.stations[%d]"), Index);
		const TSharedPtr<FJsonObject> Obj = R.AsObject(Stations[Index], Where);
		L.Stations.Add({R.String(Obj, TEXT("id"), Where), NodeRef(Obj, TEXT("node"), Where), R.Number(Obj, TEXT("transfer_s"), Where, 5.0)});
	}
	const TArray<TSharedPtr<FJsonValue>> Docks = R.Array(Root, TEXT("docks"), TEXT("$"), false);
	for (int32 Index = 0; Index < Docks.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.docks[%d]"), Index);
		const TSharedPtr<FJsonObject> Obj = R.AsObject(Docks[Index], Where);
		L.Docks.Add({R.String(Obj, TEXT("id"), Where), NodeRef(Obj, TEXT("node"), Where)});
	}

	const TArray<TSharedPtr<FJsonValue>> Sectors = R.Array(Root, TEXT("sectors"), TEXT("$"), false);
	for (int32 Index = 0; Index < Sectors.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.sectors[%d]"), Index);
		const TSharedPtr<FJsonObject> Obj = R.AsObject(Sectors[Index], Where);
		FTwinLayoutSector Sector;
		Sector.Id = R.String(Obj, TEXT("id"), Where);
		Sector.Kind = R.String(Obj, TEXT("kind"), Where);
		Sector.Polygon = ReadPoints(R, Obj, TEXT("polygon"), Where);
		Sector.SpeedLimit = R.Number(Obj, TEXT("speed_limit"), Where, 0.0);
		if (Sector.Polygon.Num() < 3)
		{
			R.Error(FTwinJsonReader::Join(Where, TEXT("polygon")), TEXT("needs at least 3 points"));
		}
		if (Sector.Kind == TEXT("speed_limit") && Sector.SpeedLimit <= 0.0)
		{
			R.Error(FTwinJsonReader::Join(Where, TEXT("speed_limit")), TEXT("required (> 0) for speed_limit sectors"));
		}
		L.Sectors.Add(MoveTemp(Sector));
	}

	const TArray<TSharedPtr<FJsonValue>> Workers = R.Array(Root, TEXT("workers"), TEXT("$"), false);
	for (int32 Index = 0; Index < Workers.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.workers[%d]"), Index);
		const TSharedPtr<FJsonObject> Obj = R.AsObject(Workers[Index], Where);
		FTwinLayoutWorkerRoute Route;
		Route.Id = R.String(Obj, TEXT("id"), Where);
		Route.Points = ReadPoints(R, Obj, TEXT("points"), Where);
		Route.Speed = R.Positive(Obj, TEXT("speed"), Where, 1.2);
		Route.PauseSeconds = R.Number(Obj, TEXT("pause_s"), Where, 2.0);
		Route.bLoop = R.Bool(Obj, TEXT("loop"), Where, false);
		const FString PauseAt = R.String(Obj, TEXT("pause_at"), Where, TEXT("ends"));
		if (PauseAt != TEXT("ends") && PauseAt != TEXT("points"))
		{
			R.Error(FTwinJsonReader::Join(Where, TEXT("pause_at")), FString::Printf(TEXT("'%s' is not ends | points"), *PauseAt));
		}
		Route.bPauseAtPoints = PauseAt == TEXT("points");
		L.Workers.Add(MoveTemp(Route));
	}

	const TArray<TSharedPtr<FJsonValue>> Doors = R.Array(Root, TEXT("doors"), TEXT("$"), false);
	for (int32 Index = 0; Index < Doors.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.doors[%d]"), Index);
		const TSharedPtr<FJsonObject> Obj = R.AsObject(Doors[Index], Where);
		FTwinLayoutDoor Door;
		Door.Id = R.String(Obj, TEXT("id"), Where);
		Door.Node = NodeRef(Obj, TEXT("node"), Where);
		const TArray<double> Center = R.Numbers(Obj, TEXT("center"), Where, 2);
		const TArray<double> Size = R.Numbers(Obj, TEXT("size"), Where, 2);
		if (Center.Num() == 2)
		{
			Door.Center = FVector2D(Center[0], Center[1]);
		}
		if (Size.Num() == 2)
		{
			Door.Size = FVector2D(Size[0], Size[1]);
		}
		Door.OpenSeconds = R.Positive(Obj, TEXT("open_s"), Where, 1.5);
		Door.HoldSeconds = R.Positive(Obj, TEXT("hold_s"), Where, 4.0);
		L.Doors.Add(MoveTemp(Door));
	}

	const TArray<TSharedPtr<FJsonValue>> Cells = R.Array(Root, TEXT("cells"), TEXT("$"), false);
	for (int32 Index = 0; Index < Cells.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.cells[%d]"), Index);
		const TSharedPtr<FJsonObject> Obj = R.AsObject(Cells[Index], Where);
		FTwinLayoutCell Cell;
		Cell.Id = R.String(Obj, TEXT("id"), Where);
		Cell.Kind = R.String(Obj, TEXT("kind"), Where, TEXT("assembly"));
		Cell.InputNode = NodeRef(Obj, TEXT("input_node"), Where);
		Cell.OutputNode = R.Has(Obj, TEXT("output_node")) ? NodeRef(Obj, TEXT("output_node"), Where) : Cell.InputNode;
		Cell.BufferCapacity = FMath::Max(static_cast<int32>(FMath::RoundToInt(R.Number(Obj, TEXT("buffer_capacity"), Where, 6.0))), 1);
		Cell.InitialBuffer = FMath::Clamp(static_cast<int32>(FMath::RoundToInt(R.Number(Obj, TEXT("initial_buffer"), Where, 4.0))), 0, Cell.BufferCapacity);
		Cell.ConsumePeriodSeconds = R.Positive(Obj, TEXT("consume_period_s"), Where, 45.0);
		Cell.LowThreshold = FMath::Max(static_cast<int32>(FMath::RoundToInt(R.Number(Obj, TEXT("low_threshold"), Where, 2.0))), 0);
		L.Cells.Add(MoveTemp(Cell));
	}

	const TArray<TSharedPtr<FJsonValue>> DynObs = R.Array(Root, TEXT("dynamic_obstacles"), TEXT("$"), false);
	for (int32 Index = 0; Index < DynObs.Num(); ++Index)
	{
		const FString Where = FString::Printf(TEXT("$.dynamic_obstacles[%d]"), Index);
		const FTwinLayoutBox Box = ReadBox(R, R.AsObject(DynObs[Index], Where), Where, TEXT("temp_pallet"), 1.0);
		const TSharedPtr<FJsonObject> Obj = R.AsObject(DynObs[Index], Where);
		FTwinLayoutDynamicObstacle Obs;
		Obs.Id = Box.Id;
		Obs.Center = Box.Center;
		Obs.Size = Box.Size;
		Obs.Height = Box.Height;
		Obs.ActiveFromSeconds = R.Number(Obj, TEXT("active_from_s"), Where, -1.0);
		Obs.ActiveToSeconds = R.Number(Obj, TEXT("active_to_s"), Where, -1.0);
		L.DynamicObstacles.Add(MoveTemp(Obs));
	}

	if (R.HasErrors())
	{
		OutErrors = R.ErrorSummary();
		return false;
	}
	Out = MoveTemp(L);
	return true;
}
