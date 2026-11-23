#include "AmrPlayerController.h"

#include "AmrFleetGameMode.h"
#include "AmrFleetHUD.h"
#include "Components/InputComponent.h"
#include "Engine/World.h"
#include "InputCoreTypes.h"
#include "TwinFleetSubsystem.h"

void AAmrPlayerController::BeginPlay()
{
	Super::BeginPlay();
	if (IsLocalController())
	{
		bShowMouseCursor = true;
		FInputModeGameAndUI Mode;
		Mode.SetHideCursorDuringCapture(false);
		Mode.SetLockMouseToViewportBehavior(EMouseLockMode::DoNotLock);
		SetInputMode(Mode);
	}
}

void AAmrPlayerController::SetupInputComponent()
{
	Super::SetupInputComponent();
	InputComponent->BindKey(EKeys::C, IE_Pressed, this, &AAmrPlayerController::CycleView);
	InputComponent->BindKey(EKeys::Equals, IE_Pressed, this, &AAmrPlayerController::Faster);
	InputComponent->BindKey(EKeys::Add, IE_Pressed, this, &AAmrPlayerController::Faster);
	InputComponent->BindKey(EKeys::Hyphen, IE_Pressed, this, &AAmrPlayerController::Slower);
	InputComponent->BindKey(EKeys::Subtract, IE_Pressed, this, &AAmrPlayerController::Slower);
	InputComponent->BindKey(EKeys::P, IE_Pressed, this, &AAmrPlayerController::TogglePause);
	InputComponent->BindKey(EKeys::H, IE_Pressed, this, &AAmrPlayerController::TogglePanel);
}

void AAmrPlayerController::CycleView()
{
	if (AAmrFleetGameMode* GameMode = GetWorld()->GetAuthGameMode<AAmrFleetGameMode>())
	{
		GameMode->CycleView();
	}
}

void AAmrPlayerController::Faster()
{
	if (UTwinFleetSubsystem* Fleet = GetWorld()->GetSubsystem<UTwinFleetSubsystem>())
	{
		Fleet->TimeScale = FMath::Min(FMath::Max(Fleet->TimeScale, 0.125) * 2.0, 64.0);
	}
}

void AAmrPlayerController::Slower()
{
	if (UTwinFleetSubsystem* Fleet = GetWorld()->GetSubsystem<UTwinFleetSubsystem>())
	{
		Fleet->TimeScale = FMath::Max(Fleet->TimeScale * 0.5, 0.125);
	}
}

void AAmrPlayerController::TogglePause()
{
	if (UTwinFleetSubsystem* Fleet = GetWorld()->GetSubsystem<UTwinFleetSubsystem>())
	{
		if (Fleet->TimeScale > 0.0)
		{
			ResumeScale = Fleet->TimeScale;
			Fleet->TimeScale = 0.0;
		}
		else
		{
			Fleet->TimeScale = ResumeScale;
		}
	}
}

void AAmrPlayerController::TogglePanel()
{
	if (AAmrFleetHUD* Hud = GetHUD<AAmrFleetHUD>())
	{
		Hud->TogglePanel();
	}
}
