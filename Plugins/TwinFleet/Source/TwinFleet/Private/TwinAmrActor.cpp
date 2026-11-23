#include "TwinAmrActor.h"

#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "TwinFleetSubsystem.h"
#include "UObject/ConstructorHelpers.h"

namespace
{
	UStaticMeshComponent* MakePart(AActor* Owner, const TCHAR* Name, UStaticMesh* Mesh, USceneComponent* Parent)
	{
		UStaticMeshComponent* Part = Owner->CreateDefaultSubobject<UStaticMeshComponent>(Name);
		Part->SetStaticMesh(Mesh);
		Part->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		Part->SetCanEverAffectNavigation(false);
		Part->SetupAttachment(Parent);
		return Part;
	}

	UMaterialInstanceDynamic* Paint(AActor* Owner, UStaticMeshComponent* Part, const FLinearColor& Color)
	{
		UMaterialInstanceDynamic* Mid = nullptr;
		if (UMaterialInterface* Base = Part->GetMaterial(0))
		{
			Mid = UMaterialInstanceDynamic::Create(Base, Owner);
			Mid->SetVectorParameterValue(TEXT("Color"), Color);
			Part->SetMaterial(0, Mid);
		}
		return Mid;
	}
}

ATwinAmrActor::ATwinAmrActor()
{
	PrimaryActorTick.bCanEverTick = false;
	Root = CreateDefaultSubobject<USceneComponent>(TEXT("Root"));
	SetRootComponent(Root);

	static ConstructorHelpers::FObjectFinder<UStaticMesh> Cube(TEXT("/Engine/BasicShapes/Cube.Cube"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> Cylinder(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
	static ConstructorHelpers::FObjectFinder<UMaterialInterface> Material(TEXT("/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial"));

	Body = MakePart(this, TEXT("Body"), Cube.Object, Root);
	Deck = MakePart(this, TEXT("Deck"), Cube.Object, Root);
	Front = MakePart(this, TEXT("Front"), Cube.Object, Root);
	Scanner = MakePart(this, TEXT("Scanner"), Cylinder.Object, Root);
	for (UStaticMeshComponent* Part : {Body.Get(), Deck.Get(), Front.Get(), Scanner.Get()})
	{
		Part->SetMaterial(0, Material.Object);
	}
	SetFootprint(0.7, 0.5, 0.35);
}

void ATwinAmrActor::BeginPlay()
{
	Super::BeginPlay();
	if (const UTwinFleetSubsystem* Fleet = GetWorld() ? GetWorld()->GetSubsystem<UTwinFleetSubsystem>() : nullptr; Fleet && Fleet->IsReady())
	{
		const FTwinRobotSpec& Spec = Fleet->GetRobotSpec();
		SetFootprint(Spec.Length, Spec.Width, Spec.Height);
	}
	Paint(this, Body, FLinearColor(0.85f, 0.85f, 0.82f));
	DeckMaterial = Paint(this, Deck, AccentColor);
	Paint(this, Front, FLinearColor(0.95f, 0.55f, 0.05f));
	Paint(this, Scanner, FLinearColor(0.9f, 0.8f, 0.1f));
}

void ATwinAmrActor::SetFootprint(double LengthM, double WidthM, double HeightM)
{
	// Engine cube/cylinder are 1 m: scale = metres; locations in cm. Unreal X = robot forward.
	const double BodyHeight = HeightM * 0.8;
	Body->SetRelativeLocation(FVector(0.0, 0.0, BodyHeight * 50.0));
	Body->SetRelativeScale3D(FVector(LengthM, WidthM, BodyHeight));
	Deck->SetRelativeLocation(FVector(0.0, 0.0, BodyHeight * 100.0 + HeightM * 10.0));
	Deck->SetRelativeScale3D(FVector(LengthM * 0.9, WidthM * 0.9, HeightM * 0.2));
	Front->SetRelativeLocation(FVector(LengthM * 50.0, 0.0, BodyHeight * 50.0));
	Front->SetRelativeScale3D(FVector(0.04, WidthM * 0.8, BodyHeight * 0.5));
	Scanner->SetRelativeLocation(FVector(LengthM * 40.0, 0.0, HeightM * 100.0 + 4.0));
	Scanner->SetRelativeScale3D(FVector(0.08, 0.08, 0.08));
}

void ATwinAmrActor::SetAccentColor(const FLinearColor& Color)
{
	AccentColor = Color;
	if (DeckMaterial)
	{
		DeckMaterial->SetVectorParameterValue(TEXT("Color"), AccentColor);
	}
}
