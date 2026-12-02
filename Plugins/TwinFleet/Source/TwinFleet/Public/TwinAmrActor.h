#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"

#include "TwinAmrActor.generated.h"

class UMaterialInstanceDynamic;
class UStaticMeshComponent;

/**
 * Visual of one AMR (no logic, no collision). The fleet subsystem writes its transform every step.
 * Origin: wheel-axis centre on the ground. Body sized from the robot spec at BeginPlay.
 */
UCLASS()
class TWINFLEET_API ATwinAmrActor : public AActor
{
	GENERATED_BODY()

public:
	ATwinAmrActor();

	virtual void BeginPlay() override;

	void SetFootprint(double LengthM, double WidthM, double HeightM);

	/** Deck colour (identifies the robot; matches its path and reservation overlay). */
	void SetAccentColor(const FLinearColor& Color);
	void SetCarrying(bool bCarrying);
	void SetBatteryVisual(double Soc, bool bCharging, bool bFault);

private:
	FLinearColor AccentColor = FLinearColor(0.15f, 0.15f, 0.16f);
	FLinearColor LastLedColor = FLinearColor::Black;

	UPROPERTY(VisibleAnywhere, Category = "Twin|Fleet")
	TObjectPtr<USceneComponent> Root;

	UPROPERTY(VisibleAnywhere, Category = "Twin|Fleet")
	TObjectPtr<UStaticMeshComponent> Body;

	UPROPERTY(VisibleAnywhere, Category = "Twin|Fleet")
	TObjectPtr<UStaticMeshComponent> Deck;

	UPROPERTY(VisibleAnywhere, Category = "Twin|Fleet")
	TObjectPtr<UStaticMeshComponent> Front;

	UPROPERTY(VisibleAnywhere, Category = "Twin|Fleet")
	TObjectPtr<UStaticMeshComponent> Scanner;

	UPROPERTY(VisibleAnywhere, Category = "Twin|Fleet")
	TObjectPtr<UStaticMeshComponent> CargoBox;

	UPROPERTY(VisibleAnywhere, Category = "Twin|Fleet")
	TObjectPtr<UStaticMeshComponent> BatteryLed;

	UPROPERTY(Transient)
	TObjectPtr<UMaterialInstanceDynamic> DeckMaterial;

	UPROPERTY(Transient)
	TObjectPtr<UMaterialInstanceDynamic> BatteryLedMaterial;
};
