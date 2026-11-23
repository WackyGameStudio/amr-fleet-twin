#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "TwinWarehouseActor.generated.h"

class UInstancedStaticMeshComponent;
class UMaterialInterface;
class UStaticMesh;
struct FTwinLayout;

/**
 * Builds the warehouse visuals from a layout at runtime: floor, walls, racks and conveyors, floor overlays for
 * sectors, lane lines for the travel graph, node markers, charging docks and worker routes.
 *
 * Everything is instanced (one instanced mesh component per colour), without collision: the fleet simulation is
 * kinematic and does its own geometry checks. The actor transform is the layout frame (ROS metres -> Unreal).
 */
UCLASS()
class TWINFLEET_API ATwinWarehouseActor : public AActor
{
	GENERATED_BODY()

public:
	ATwinWarehouseActor();

	void Build(const FTwinLayout& Layout);

	/** Show the travel graph, sectors and worker routes on the floor. */
	UPROPERTY(EditAnywhere, Category = "Twin|Fleet")
	bool bShowGraph = true;

private:
	UInstancedStaticMeshComponent* Layer(const FName& Name, UStaticMesh* Mesh, const FLinearColor& Color);
	/** Axis-aligned box: centre and size in layout metres, from Z0 up by Height. */
	static void AddBox(UInstancedStaticMeshComponent* Ism, const FVector2D& Center, const FVector2D& Size, double Z0, double Height);
	/** Flat strip on the floor from A to B. */
	static void AddStrip(UInstancedStaticMeshComponent* Ism, const FVector2D& A, const FVector2D& B, double Width, double Z0, double Thickness);
	static void AddDisc(UInstancedStaticMeshComponent* Ism, const FVector2D& Center, double Diameter, double Z0, double Height);

	UPROPERTY()
	TObjectPtr<USceneComponent> Root;

	UPROPERTY()
	TArray<TObjectPtr<UInstancedStaticMeshComponent>> MeshLayers;

	UPROPERTY()
	TObjectPtr<UStaticMesh> CubeMesh;

	UPROPERTY()
	TObjectPtr<UStaticMesh> CylinderMesh;

	UPROPERTY()
	TObjectPtr<UMaterialInterface> BaseMaterial;
};
