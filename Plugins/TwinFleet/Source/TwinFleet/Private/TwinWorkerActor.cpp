#include "TwinWorkerActor.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "UObject/ConstructorHelpers.h"

namespace
{
	UStaticMeshComponent* MakeWorkerPart(AActor* Owner, const TCHAR* Name, UStaticMesh* Mesh, USceneComponent* Parent)
	{
		UStaticMeshComponent* Part = Owner->CreateDefaultSubobject<UStaticMeshComponent>(Name);
		Part->SetStaticMesh(Mesh);
		Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Part->SetCanEverAffectNavigation(false);
		Part->SetupAttachment(Parent);
		return Part;
	}

	void PaintWorkerPart(AActor* Owner, UStaticMeshComponent* Part, const FLinearColor& Color)
	{
		if (UMaterialInterface* Base = Part->GetMaterial(0))
		{
			UMaterialInstanceDynamic* Mid = UMaterialInstanceDynamic::Create(Base, Owner);
			Mid->SetVectorParameterValue(TEXT("Color"), Color);
			Part->SetMaterial(0, Mid);
		}
	}
}

ATwinWorkerActor::ATwinWorkerActor()
{
	PrimaryActorTick.bCanEverTick = false;
	Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	SetRootComponent(Root);

	static ConstructorHelpers::FObjectFinder<UStaticMesh> Cylinder(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Sphere(TEXT("/Engine/BasicShapes/Sphere.Sphere"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Material(TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));

	Legs = MakeWorkerPart(this, TEXT("Legs"), Cylinder.Object, Root);
	Vest = MakeWorkerPart(this, TEXT("Vest"), Cylinder.Object, Root);
	Head = MakeWorkerPart(this, TEXT("Head"), Sphere.Object, Root);
	for (UStaticMeshComponent* Part : {Legs.Get(), Vest.Get(), Head.Get()})
	{
		Part->SetMaterial(0, Material.Object);
	}
	SetRadius(0.25);
}

void ATwinWorkerActor::BeginPlay()
{
	Super::BeginPlay();
	PaintWorkerPart(this, Legs, FLinearColor(0.12f, 0.14f, 0.22f));
	PaintWorkerPart(this, Vest, FLinearColor(1.0f, 0.85f, 0.0f));
	PaintWorkerPart(this, Head, FLinearColor(0.85f, 0.65f, 0.5f));
}

void ATwinWorkerActor::SetRadius(double RadiusM)
{
	// Engine cylinder / sphere are 1 m tall / wide, pivot at the centre; locations in cm.
	const double Diameter = 2.0 * RadiusM;
	Legs->SetRelativeLocation(FVector(0.0, 0.0, 45.0));
	Legs->SetRelativeScale3D(FVector(Diameter * 0.75, Diameter * 0.75, 0.9));
	Vest->SetRelativeLocation(FVector(0.0, 0.0, 120.0));
	Vest->SetRelativeScale3D(FVector(Diameter * 0.75, Diameter, 0.6));
	Head->SetRelativeLocation(FVector(0.0, 0.0, 165.0));
	Head->SetRelativeScale3D(FVector(0.24, 0.24, 0.26));
}
