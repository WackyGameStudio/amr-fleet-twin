#pragma once

#include "CoreMinimal.h"
#include "GameFramework/HUD.h"

#include "AmrFleetHUD.generated.h"

class UAmrControlPanel;

/**
 * Shows the UMG control panel (UAmrControlPanel). -AmrTextHUD switches to the older plain text overlay
 * (layout, simulation time and speed, per-robot state); -AmrNoHUD hides both. Key H hides / shows the panel.
 */
UCLASS()
class AMRFLEETTWIN_API AAmrFleetHUD : public AHUD
{
	GENERATED_BODY()

public:
	virtual void BeginPlay() override;
	virtual void DrawHUD() override;

	/** Show / hide the control panel (key H). */
	void TogglePanel();

private:
	UPROPERTY()
	TObjectPtr<UAmrControlPanel> Panel;

	bool bShowOverlay = false;
};
