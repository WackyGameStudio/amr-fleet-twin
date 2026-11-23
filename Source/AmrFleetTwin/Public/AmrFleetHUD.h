#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"

#include "AmrFleetHUD.generated.h"

/** Text overlay: layout, simulation time and speed, and per-robot state. Hide with -AmrNoHUD. */
UCLASS()
class AMRFLEETTWIN_API AAmrFleetHUD : public AHUD
{
	GENERATED_BODY()

public:
	virtual void BeginPlay() override;
	virtual void DrawHUD() override;

private:
	bool bShowOverlay = true;
};
