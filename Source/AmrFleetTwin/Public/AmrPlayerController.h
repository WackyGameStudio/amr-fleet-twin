#pragma once

#include "CoreMinimal.h"
#include "GameFramework/PlayerController.h"

#include "AmrPlayerController.generated.h"

/** Keys: C cycle view (top / chase / free fly), = and - double or halve the simulation speed, P pause the simulation. */
UCLASS()
class AMRFLEETTWIN_API AAmrPlayerController : public APlayerController
{
	GENERATED_BODY()

protected:
	virtual void SetupInputComponent() override;

private:
	void CycleView();
	void Faster();
	void Slower();
	void TogglePause();

	double ResumeScale = 1.0;
};
