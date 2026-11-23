#pragma once

#include "CoreMinimal.h"
#include "GameFramework/GameModeBase.h"

#include "AmrFleetGameMode.generated.h"

class ACameraActor;
class FAmrPerfRecorder;
class ATwinWarehouseActor;
class UTwinFleetSubsystem;

UENUM()
enum class EAmrView : uint8
{
	Top,
	Chase,
	Free
};

/**
 * Sets up the warehouse twin: loads the layout and robot type into the fleet subsystem, builds the warehouse,
 * spawns the robots on docks / parking spots, feeds saturated transport demand, and owns the cameras.
 *
 * Command line (a scenario file first, then single overrides):
 *   -AmrScenario=<path>         scenario file (format amrtwin-scenario, see TwinFleetScenario.h)
 *   -AmrLayout=<id or path>     layout (default w1_base -> layouts/w1_base.json)
 *   -AmrRobot=<path>            robot type (default robots/amr_small.json)
 *   -AmrRobots=<n>              number of robots (default 6)
 *   -AmrTraffic=on|off          reservation traffic control (default on)
 *   -AmrSafety=off|speed_linked|fixed_large   safety fields (default speed_linked)
 *   -AmrWorkers=<n>             workers walking the layout's worker routes (default 0)
 *   -AmrSeed=<n>                demand seed (default 1)
 *   -AmrTimeScale=<x>           simulation speed-up (fleet subsystem)
 *   -AmrChase=<robot index>     robot followed by the chase camera (default 0)
 *   -AmrShots=top,chase         unattended screenshots in order, then exit
 *   -AmrShotDelay=<seconds>     game time before the first capture (default 3)
 *   -AmrShotDir=<dir>           output folder (default Saved/Screenshots/Amr)
 *   -AmrShotUI                  include the control panel in the screenshots
 *   -AmrPerf=<seconds>          performance run (frame and tick times), see AmrPerfRecorder.h
 */
UCLASS()
class AMRFLEETTWIN_API AAmrFleetGameMode : public AGameModeBase
{
	GENERATED_BODY()

public:
	AAmrFleetGameMode();

	virtual void StartPlay() override;
	virtual void Tick(float DeltaSeconds) override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;

	void CycleView();
	void SetView(EAmrView NewView);
	EAmrView GetView() const { return View; }
	/** Chase camera on this robot. */
	void FollowRobot(int32 RobotId);
	int32 GetChaseRobot() const { return ChaseRobot; }
	const FString& GetSetupError() const { return SetupError; }

private:
	void SetupTwin();
	void UpdateChaseCamera();
	void HandleScreenshot(int32 Width, int32 Height, const TArray<FColor>& Colors);
	UTwinFleetSubsystem* Fleet() const;

	UPROPERTY()
	TObjectPtr<ATwinWarehouseActor> Warehouse;

	UPROPERTY()
	TObjectPtr<ACameraActor> TopCamera;

	UPROPERTY()
	TObjectPtr<ACameraActor> ChaseCamera;

	EAmrView View = EAmrView::Top;
	FString SetupError;
	int32 ChaseRobot = 0;

	TArray<EAmrView> ShotViews;
	FString ShotDir;
	double ShotDelay = 3.0;
	int32 ShotIndex = 0;
	int32 FramesInView = 0;
	bool bShotPending = false;
	bool bShotUI = false;
	FDelegateHandle ScreenshotHandle;
	TSharedPtr<FAmrPerfRecorder> Perf;
};
