#include "TwinWarehouseActor.h"

#include "Components/InstancedStaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "TwinFleetModule.h"
#include "TwinFrames.h"
#include "TwinLayout.h"
#include "UObject/ConstructorHelpers.h"

namespace TwinWarehouseColors
{
	const FLinearColor Floor(0.42f, 0.42f, 0.40f);
	const FLinearColor Wall(0.25f, 0.26f, 0.28f);
	const FLinearColor Rack(0.08f, 0.20f, 0.55f);
	const FLinearColor RackBeam(0.85f, 0.35f, 0.05f);
	const FLinearColor Conveyor(0.10f, 0.10f, 0.11f);
	const FLinearColor ConveyorBelt(0.35f, 0.35f, 0.33f);
	const FLinearColor Machine(0.16f, 0.21f, 0.26f);
	const FLinearColor MachineTrim(0.92f, 0.68f, 0.08f);
	const FLinearColor ChargerPad(0.06f, 0.55f, 0.42f);
	const FLinearColor FreeSpaceSector(0.18f, 0.45f, 0.62f);
	const FLinearColor FactorySector(0.24f, 0.30f, 0.26f);
	const FLinearColor WarehouseSector(0.26f, 0.27f, 0.32f);
	const FLinearColor ChargingSector(0.14f, 0.40f, 0.28f);
	const FLinearColor SpeedSector(0.75f, 0.60f, 0.10f);
	const FLinearColor WorkerZone(0.95f, 0.45f, 0.05f);
	const FLinearColor Forbidden(0.65f, 0.08f, 0.08f);
	const FLinearColor LaneDouble(0.85f, 0.85f, 0.85f);
	const FLinearColor LaneSingle(0.10f, 0.60f, 0.25f);
	const FLinearColor LaneOneWay(0.95f, 0.45f, 0.05f);
	const FLinearColor Pickup(0.10f, 0.60f, 0.25f);
	const FLinearColor Station(0.75f, 0.10f, 0.60f);
	const FLinearColor Dock(0.05f, 0.45f, 0.85f);
	const FLinearColor Park(0.40f, 0.40f, 0.80f);
	const FLinearColor Waypoint(0.85f, 0.85f, 0.85f);
	const FLinearColor WorkerRoute(0.85f, 0.10f, 0.10f);
}

ATwinWarehouseActor::ATwinWarehouseActor()
{
	PrimaryActorTick.bCanEverTick = false;
	Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	SetRootComponent(Root);

	static ConstructorHelpers::FObjectFinder<UStaticMesh> Cube(TEXT("/Engine/BasicShapes/Cube.Cube"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Cylinder(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Material(TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));
	CubeMesh = Cube.Object;
	CylinderMesh = Cylinder.Object;
	BaseMaterial = Material.Object;
}

UInstancedStaticMeshComponent* ATwinWarehouseActor::Layer(const FName& Name, UStaticMesh* Mesh, const FLinearColor& Color)
{
	UInstancedStaticMeshComponent* Ism = NewObject<UInstancedStaticMeshComponent>(this, Name);
	Ism->SetStaticMesh(Mesh);
	Ism->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	Ism->SetCanEverAffectNavigation(false);
	UMaterialInstanceDynamic* Mid = UMaterialInstanceDynamic::Create(BaseMaterial, this);
	Mid->SetVectorParameterValue(TEXT("Color"), Color);
	Ism->SetMaterial(0, Mid);
	Ism->SetupAttachment(Root);
	Ism->RegisterComponent();
	MeshLayers.Add(Ism);
	return Ism;
}

void ATwinWarehouseActor::AddBox(UInstancedStaticMeshComponent* Ism, const FVector2D& Center, const FVector2D& Size, double Z0, double Height)
{
	// Engine cube: 1 m edge, pivot at the centre -> scale is the size in metres.
	const FVector Location = TwinFrames::RosToUePosition(FVector(Center.X, Center.Y, Z0 + Height * 0.5));
	Ism->AddInstance(FTransform(FRotator::ZeroRotator, Location, FVector(Size.X, Size.Y, Height)));
}

void ATwinWarehouseActor::AddStrip(UInstancedStaticMeshComponent* Ism, const FVector2D& A, const FVector2D& B, double Width, double Z0, double Thickness)
{
	const FVector2D Delta = B - A;
	const double Length = Delta.Size();
	if (Length < 1e-6)
	{
		return;
	}
	const FVector2D Mid = 0.5 * (A + B);
	const FRotator Rotation = TwinFrames::RosToUeRotator(0.0, 0.0, FMath::Atan2(Delta.Y, Delta.X));
	const FVector Location = TwinFrames::RosToUePosition(FVector(Mid.X, Mid.Y, Z0 + Thickness * 0.5));
	Ism->AddInstance(FTransform(Rotation, Location, FVector(Length, Width, Thickness)));
}

void ATwinWarehouseActor::AddDisc(UInstancedStaticMeshComponent* Ism, const FVector2D& Center, double Diameter, double Z0, double Height)
{
	// Engine cylinder: 1 m diameter, 1 m tall, pivot at the centre.
	const FVector Location = TwinFrames::RosToUePosition(FVector(Center.X, Center.Y, Z0 + Height * 0.5));
	Ism->AddInstance(FTransform(FRotator::ZeroRotator, Location, FVector(Diameter, Diameter, Height)));
}

void ATwinWarehouseActor::Build(const FTwinLayout& Layout)
{
	using namespace TwinWarehouseColors;
	for (UInstancedStaticMeshComponent* Ism : MeshLayers)
	{
		if (Ism)
		{
			Ism->DestroyComponent();
		}
	}
	MeshLayers.Reset();

	// Floor (top at z = 0) and walls
	AddBox(Layer(TEXT("Floor"), CubeMesh, Floor), Layout.Bounds.Center, Layout.Bounds.Size + FVector2D(2.0), -0.1, 0.1);
	UInstancedStaticMeshComponent* Walls = Layer(TEXT("Walls"), CubeMesh, Wall);
	for (const FTwinLayoutBox& Box : Layout.Walls)
	{
		AddBox(Walls, Box.Center, Box.Size, 0.0, Box.Height);
	}

	// Racks: uprights block + orange beams every 1 m of height; conveyors: frame + belt
	UInstancedStaticMeshComponent* Racks = Layer(TEXT("Racks"), CubeMesh, Rack);
	UInstancedStaticMeshComponent* Beams = Layer(TEXT("RackBeams"), CubeMesh, RackBeam);
	UInstancedStaticMeshComponent* Conveyors = Layer(TEXT("Conveyors"), CubeMesh, Conveyor);
	UInstancedStaticMeshComponent* Belts = Layer(TEXT("ConveyorBelts"), CubeMesh, ConveyorBelt);
	UInstancedStaticMeshComponent* Machines = Layer(TEXT("Machines"), CubeMesh, Machine);
	UInstancedStaticMeshComponent* MachineTrims = Layer(TEXT("MachineTrims"), CubeMesh, MachineTrim);
	UInstancedStaticMeshComponent* ChargerPads = Layer(TEXT("ChargerPads"), CubeMesh, ChargerPad);
	for (const FTwinLayoutBox& Box : Layout.Racks)
	{
		if (Box.Kind == TEXT("conveyor"))
		{
			AddBox(Conveyors, Box.Center, Box.Size, 0.0, Box.Height - 0.05);
			AddBox(Belts, Box.Center, Box.Size - FVector2D(0.1, 0.2), Box.Height - 0.05, 0.05);
			continue;
		}
		if (Box.Kind == TEXT("machine"))
		{
			AddBox(MachineTrims, Box.Center, Box.Size, 0.0, 0.18);
			AddBox(Machines, Box.Center, Box.Size - FVector2D(0.18), 0.18, Box.Height - 0.36);
			AddBox(MachineTrims, Box.Center, FVector2D(0.35, 0.35), Box.Height - 0.18, 0.18);
			continue;
		}
		if (Box.Kind == TEXT("charger"))
		{
			AddBox(ChargerPads, Box.Center, Box.Size, 0.0, 0.06);
			AddBox(Machines, Box.Center, FVector2D(FMath::Min(Box.Size.X, 0.6), FMath::Min(Box.Size.Y, 0.6)), 0.06, Box.Height - 0.06);
			continue;
		}
		AddBox(Racks, Box.Center, Box.Size - FVector2D(0.1), 0.0, Box.Height);
		for (double Z = 1.0; Z < Box.Height; Z += 1.0)
		{
			AddBox(Beams, Box.Center, Box.Size + FVector2D(0.02), Z, 0.12);
		}
	}

	// Charging docks: charger block just beyond the dock node, in the node heading
	UInstancedStaticMeshComponent* Chargers = Layer(TEXT("Chargers"), CubeMesh, Dock);
	for (const FTwinLayoutDock& DockEntry : Layout.Docks)
	{
		const FTwinLayoutNode& Node = Layout.Nodes[DockEntry.Node];
		const double Yaw = FMath::DegreesToRadians(Node.HeadingDeg.Get(0.0));
		const FVector2D Forward(FMath::Cos(Yaw), FMath::Sin(Yaw));
		AddBox(Chargers, Node.Position + Forward * 0.65, FVector2D(FMath::Abs(Forward.X) > 0.5 ? 0.25 : 0.6, FMath::Abs(Forward.X) > 0.5 ? 0.6 : 0.25), 0.0, 0.45);
	}

	if (!bShowGraph)
	{
		return;
	}

	// Sectors as floor overlays (bounding boxes; v1 sectors are rectangles)
	UInstancedStaticMeshComponent* SpeedLayer = Layer(TEXT("SpeedSectors"), CubeMesh, SpeedSector);
	UInstancedStaticMeshComponent* ForbiddenLayer = Layer(TEXT("ForbiddenSectors"), CubeMesh, Forbidden);
	UInstancedStaticMeshComponent* WorkerLayer = Layer(TEXT("WorkerZones"), CubeMesh, WorkerZone);
	UInstancedStaticMeshComponent* FreeSpaceLayer = Layer(TEXT("FreeSpaceZones"), CubeMesh, FreeSpaceSector);
	UInstancedStaticMeshComponent* FactoryLayer = Layer(TEXT("FactoryZones"), CubeMesh, FactorySector);
	UInstancedStaticMeshComponent* WarehouseLayer = Layer(TEXT("WarehouseZones"), CubeMesh, WarehouseSector);
	UInstancedStaticMeshComponent* ChargingLayer = Layer(TEXT("ChargingZones"), CubeMesh, ChargingSector);
	for (const FTwinLayoutSector& Sector : Layout.Sectors)
	{
		const FBox2D Bounds = Sector.Bounds();
		if (Sector.Kind == TEXT("worker_zone"))
		{
			const FVector2D C[4] = {Bounds.Min, FVector2D(Bounds.Max.X, Bounds.Min.Y), Bounds.Max, FVector2D(Bounds.Min.X, Bounds.Max.Y)};
			for (int32 Index = 0; Index < 4; ++Index)
			{
				AddStrip(WorkerLayer, C[Index], C[(Index + 1) % 4], 0.12, 0.0, 0.006);
			}
			continue;
		}
		UInstancedStaticMeshComponent* TargetLayer = SpeedLayer;
		double ZHeight = 0.003;
		if (Sector.Kind == TEXT("forbidden"))
		{
			TargetLayer = ForbiddenLayer;
		}
		else if (Sector.Kind == TEXT("free_space"))
		{
			TargetLayer = FreeSpaceLayer;
			ZHeight = 0.002;
		}
		else if (Sector.Kind == TEXT("factory_zone"))
		{
			TargetLayer = FactoryLayer;
			ZHeight = 0.001;
		}
		else if (Sector.Kind == TEXT("warehouse_zone"))
		{
			TargetLayer = WarehouseLayer;
			ZHeight = 0.001;
		}
		else if (Sector.Kind == TEXT("charging_zone"))
		{
			TargetLayer = ChargingLayer;
			ZHeight = 0.002;
		}
		AddBox(TargetLayer, Bounds.GetCenter(), Bounds.GetSize(), 0.0, ZHeight);
	}

	// Travel graph: lane lines and node markers
	UInstancedStaticMeshComponent* Double = Layer(TEXT("LanesDouble"), CubeMesh, LaneDouble);
	UInstancedStaticMeshComponent* Single = Layer(TEXT("LanesSingle"), CubeMesh, LaneSingle);
	UInstancedStaticMeshComponent* OneWay = Layer(TEXT("LanesOneWay"), CubeMesh, LaneOneWay);
	for (const FTwinLayoutEdge& Edge : Layout.Edges)
	{
		UInstancedStaticMeshComponent* Target = Edge.bOneWay ? OneWay : (Edge.bSingleLane ? Single : Double);
		const FVector2D A = Layout.Nodes[Edge.A].Position;
		const FVector2D B = Layout.Nodes[Edge.B].Position;
		AddStrip(Target, A, B, 0.08, 0.0, 0.008);
		if (Edge.bOneWay)
		{
			// Chevron at 60 % of the edge pointing A -> B
			const FVector2D Dir = (B - A).GetSafeNormal();
			const FVector2D Tip = A + (B - A) * 0.6;
			const FVector2D Side(-Dir.Y, Dir.X);
			AddStrip(OneWay, Tip - Dir * 0.35 + Side * 0.25, Tip, 0.08, 0.0, 0.01);
			AddStrip(OneWay, Tip - Dir * 0.35 - Side * 0.25, Tip, 0.08, 0.0, 0.01);
		}
	}
	TMap<FString, UInstancedStaticMeshComponent*> NodeLayers;
	NodeLayers.Add(TEXT("pickup"), Layer(TEXT("NodesPickup"), CylinderMesh, Pickup));
	NodeLayers.Add(TEXT("station"), Layer(TEXT("NodesStation"), CylinderMesh, Station));
	NodeLayers.Add(TEXT("dock"), Layer(TEXT("NodesDock"), CylinderMesh, Dock));
	NodeLayers.Add(TEXT("park"), Layer(TEXT("NodesPark"), CylinderMesh, Park));
	NodeLayers.Add(TEXT("waypoint"), Layer(TEXT("NodesWaypoint"), CylinderMesh, Waypoint));
	for (const FTwinLayoutNode& Node : Layout.Nodes)
	{
		UInstancedStaticMeshComponent** Target = NodeLayers.Find(Node.Kind);
		const bool bMajor = Node.Kind != TEXT("waypoint");
		AddDisc(Target ? *Target : NodeLayers[TEXT("waypoint")], Node.Position, bMajor ? 0.45 : 0.25, 0.0, 0.012);
	}

	// Worker routes: dashed strips
	UInstancedStaticMeshComponent* Routes = Layer(TEXT("WorkerRoutes"), CubeMesh, WorkerRoute);
	for (const FTwinLayoutWorkerRoute& Route : Layout.Workers)
	{
		TArray<FVector2D> Points = Route.Points;
		if (Route.bLoop && Points.Num() > 2)
		{
			Points.Add(Points[0]);
		}
		for (int32 Index = 0; Index + 1 < Points.Num(); ++Index)
		{
			const FVector2D A = Points[Index];
			const FVector2D B = Points[Index + 1];
			const double Length = FVector2D::Distance(A, B);
			const FVector2D Dir = (B - A) / FMath::Max(Length, 1e-6);
			for (double S = 0.0; S < Length; S += 0.6)
			{
				AddStrip(Routes, A + Dir * S, A + Dir * FMath::Min(S + 0.3, Length), 0.06, 0.0, 0.01);
			}
		}
	}

	int32 Instances = 0;
	for (const UInstancedStaticMeshComponent* Ism : MeshLayers)
	{
		Instances += Ism->GetInstanceCount();
	}
	UE_LOG(LogTwinFleet, Display, TEXT("Warehouse '%s' built: %d racks/conveyors, %d edges, %d nodes, %d instances in %d layers"),
		*Layout.Id, Layout.Racks.Num(), Layout.Edges.Num(), Layout.Nodes.Num(), Instances, MeshLayers.Num());
}
