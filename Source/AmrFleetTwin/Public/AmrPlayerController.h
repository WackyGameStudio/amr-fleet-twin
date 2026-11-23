#pragma once

#include "CoreMinimal.h"
#include "GameFramework/PlayerController.h"

#include "AmrPlayerController.generated.h"

/**
 * Keys: C cycle view (top / chase / free fly), = and - double or halve the simulation speed, P pause the simulation,
 * H hide / show the control panel.
 * The control panel buttons call the same functions. The mouse cursor stays visible for the panel.
 */
UCLASS()
class AMRFLEETTWIN_API AAmrPlayerController : public APlayerController
{
	GENERATED_BODY()

public:
	void CycleView();
	void Faster();
	void Slower();
	void TogglePause();
	void TogglePanel();

protected:
	virtual void BeginPlay() override;
	virtual void SetupInputComponent() override;

private:
	double ResumeScale = 1.0;
};
