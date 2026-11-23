#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "TwinWorkerActor.generated.h"

class UStaticMeshComponent;

/** Visual of one walking worker (no logic, no collision): body, high-visibility vest, head. Origin on the ground. */
UCLASS()
class TWINFLEET_API ATwinWorkerActor : public AActor
{
	GENERATED_BODY()

public:
	ATwinWorkerActor();

	virtual void BeginPlay() override;

	/** Body radius in metres (matches the radius the scanners see). */
	void SetRadius(double RadiusM);

private:
	UPROPERTY(VisibleAnywhere, Category = "Twin|Fleet")
	TObjectPtr<USceneComponent> Root;

	UPROPERTY(VisibleAnywhere, Category = "Twin|Fleet")
	TObjectPtr<UStaticMeshComponent> Legs;

	UPROPERTY(VisibleAnywhere, Category = "Twin|Fleet")
	TObjectPtr<UStaticMeshComponent> Vest;

	UPROPERTY(VisibleAnywhere, Category = "Twin|Fleet")
	TObjectPtr<UStaticMeshComponent> Head;
};
