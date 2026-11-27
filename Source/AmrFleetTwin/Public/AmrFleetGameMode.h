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
	Free,
	/** Oblique camera circling the floor (recordings only, not in the C key cycle). */
	Orbit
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
 *   -AmrShotUI                  include the control panel in the screenshots (and recordings)
 *   -AmrRecord=<seconds>        record a PNG frame sequence of this many video seconds after the shot delay, then exit.
 *                               Each frame advances the fleet by exactly (1 / fps) * time scale, so the frames are evenly
 *                               spaced in simulation time however long a frame takes to render and write.
 *   -AmrRecordFps=<fps>         frames per video second (default 30)
 *   -AmrRecordWarmup=<seconds>  simulated time stepped headless before the first frame (default 0)
 *   -AmrRecordView=top|chase|orbit   camera while recording (default top)
 *   -AmrRecordTimeScale=<x>     simulation speed-up from the first recorded frame (default: keep -AmrTimeScale)
 *   -AmrOrbitDegPerSec=<deg>    orbit camera turn rate per video second (default 4)
 *   -AmrOrbitStart=<deg> -AmrOrbitPitch=<deg> -AmrOrbitDistance=<x floor span>   orbit camera placement
 *                               (defaults -115, 55, 1.05)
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
	void UpdateOrbitCamera(double Seconds);
	void TickRecording();
	void HandleScreenshot(int32 Width, int32 Height, const TArray<FColor>& Colors);
	UTwinFleetSubsystem* Fleet() const;

	UPROPERTY()
	TObjectPtr<ATwinWarehouseActor> Warehouse;

	UPROPERTY()
	TObjectPtr<ACameraActor> TopCamera;

	UPROPERTY()
	TObjectPtr<ACameraActor> ChaseCamera;

	UPROPERTY()
	TObjectPtr<ACameraActor> OrbitCamera;

	/** Layout frame: floor centre and size (m), for the orbit camera. */
	FVector2D FloorCenter = FVector2D::ZeroVector;
	FVector2D FloorSize = FVector2D(40.0, 28.0);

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

	// Frame-sequence recording (-AmrRecord)
	double RecordSeconds = 0.0;
	int32 RecordFps = 30;
	EAmrView RecordView = EAmrView::Top;
	double RecordTimeScale = -1.0;
	double OrbitDegPerSec = 4.0;
	double OrbitStartDeg = -115.0;
	double OrbitPitchDeg = 55.0;
	double OrbitDistance = 1.05;
	int32 RecordFrame = 0;
	int32 RecordFrames = 0;
	bool bRecording = false;

	FDelegateHandle ScreenshotHandle;
	TSharedPtr<FAmrPerfRecorder> Perf;
};
