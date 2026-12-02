#pragma once

#include "CoreMinimal.h"

/**
 * Warehouse layout (layouts/*.json, format "amrtwin-layout" v1). Same file the Python tools generate and validate
 * (python/src/amr_fleet_twin/layout). Frame: ROS convention, metres, x east, y north, origin at the floor centre.
 */
struct TWINFLEET_API FTwinLayoutBox
{
	FString Id;
	FString Kind; // "rack" | "conveyor" | "wall" | "bounds"
	FVector2D Center = FVector2D::ZeroVector;
	FVector2D Size = FVector2D::ZeroVector;
	double Height = 0.0;

	FVector2D Min() const { return Center - Size * 0.5; }
	FVector2D Max() const { return Center + Size * 0.5; }
	bool Contains(const FVector2D& P, double Margin = 0.0) const;
};

struct TWINFLEET_API FTwinLayoutNode
{
	FString Id;
	FVector2D Position = FVector2D::ZeroVector;
	FString Kind; // waypoint | pickup | station | dock | park
	TOptional<double> HeadingDeg;
};

struct TWINFLEET_API FTwinLayoutEdge
{
	int32 A = INDEX_NONE;
	int32 B = INDEX_NONE;
	bool bOneWay = false;
	bool bSingleLane = false;
	double Width = 3.0;
	/** m/s, 0 = no edge-specific limit. */
	double SpeedLimit = 0.0;
	/** Single-lane corridor this edge belongs to (reserved as a whole by traffic control). Empty = none. */
	FString Corridor;
	/** Lateral detour tolerance (m) allowed around this edge in HybridAmr mode (0 = strict corridor). */
	double CorridorTolerance = 0.0;
};

struct TWINFLEET_API FTwinLayoutDoor
{
	FString Id;
	int32 Node = INDEX_NONE;
	FVector2D Center = FVector2D::ZeroVector;
	FVector2D Size = FVector2D(0.3, 3.0);
	double OpenSeconds = 1.5;
	double HoldSeconds = 4.0;
};

struct TWINFLEET_API FTwinLayoutCell
{
	FString Id;
	FString Kind; // machining | assembly | qc | packing
	int32 InputNode = INDEX_NONE;
	int32 OutputNode = INDEX_NONE;
	int32 BufferCapacity = 6;
	int32 InitialBuffer = 4;
	double ConsumePeriodSeconds = 45.0;
	int32 LowThreshold = 2;
};

struct TWINFLEET_API FTwinLayoutDynamicObstacle
{
	FString Id;
	FVector2D Center = FVector2D::ZeroVector;
	FVector2D Size = FVector2D(1.0, 1.0);
	double Height = 1.0;
	double ActiveFromSeconds = -1.0;
	double ActiveToSeconds = -1.0;

	bool IsActiveAt(double SimTime) const
	{
		return ActiveFromSeconds >= 0.0 && SimTime >= ActiveFromSeconds && (ActiveToSeconds < 0.0 || SimTime < ActiveToSeconds);
	}
};

struct TWINFLEET_API FTwinLayoutStation
{
	FString Id;
	int32 Node = INDEX_NONE;
	double TransferSeconds = 5.0;
};

struct TWINFLEET_API FTwinLayoutDock
{
	FString Id;
	int32 Node = INDEX_NONE;
};

struct TWINFLEET_API FTwinLayoutSector
{
	FString Id;
	FString Kind; // forbidden | speed_limit | worker_zone
	TArray<FVector2D> Polygon;
	double SpeedLimit = 0.0;

	bool Contains(const FVector2D& P) const;
	FBox2D Bounds() const;
};

struct TWINFLEET_API FTwinLayoutWorkerRoute
{
	FString Id;
	TArray<FVector2D> Points;
	double Speed = 1.2;
	double PauseSeconds = 2.0;
	bool bLoop = false;
	/** Pause at every point ("pause_at": "points", e.g. a picker at each bay) instead of only at the ends. */
	bool bPauseAtPoints = false;
};

struct TWINFLEET_API FTwinLayout
{
	FString Id;
	FString Description;
	FString SourcePath;
	FTwinLayoutBox Bounds;
	double WallHeight = 4.0;
	TArray<FTwinLayoutBox> Walls;
	TArray<FTwinLayoutBox> Racks; // racks and conveyors (Kind tells them apart)
	TArray<FTwinLayoutNode> Nodes;
	TArray<FTwinLayoutEdge> Edges;
	TArray<FTwinLayoutStation> Stations;
	TArray<FTwinLayoutDock> Docks;
	TArray<FTwinLayoutSector> Sectors;
	TArray<FTwinLayoutWorkerRoute> Workers;
	TArray<FTwinLayoutDoor> Doors;
	TArray<FTwinLayoutCell> Cells;
	TArray<FTwinLayoutDynamicObstacle> DynamicObstacles;

	int32 FindNode(const FString& NodeId) const;
	TArray<int32> NodesOfKind(const FString& Kind) const;
	bool IsInFreeSpace(const FVector2D& Point) const;

	/** Parse a layout. All problems are reported at once (one per line) in OutErrors. */
	static bool Parse(const FString& Text, const FString& SourceName, FTwinLayout& Out, FString& OutErrors);
	static bool LoadFile(const FString& Path, FTwinLayout& Out, FString& OutErrors);

private:
	TMap<FString, int32> NodeIndex;
};
