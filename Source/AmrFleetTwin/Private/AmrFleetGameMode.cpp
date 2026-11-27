#include "AmrFleetGameMode.h"

#include "AmrFleetHUD.h"
#include "AmrFleetTwin.h"
#include "AmrPerfRecorder.h"
#include "AmrPlayerController.h"
#include "Camera/CameraActor.h"
#include "Camera/CameraComponent.h"
#include "Engine/GameViewportClient.h"
#include "Engine/World.h"
#include "GameFramework/SpectatorPawn.h"
#include "HAL/FileManager.h"
#include "HAL/PlatformMisc.h"
#include "ImageCore.h"
#include "ImageUtils.h"
#include "Misc/CommandLine.h"
#include "Misc/Parse.h"
#include "Misc/Paths.h"
#include "ShaderCompiler.h"
#include "TwinAmrActor.h"
#include "TwinFleetScenario.h"
#include "TwinFleetSubsystem.h"
#include "TwinJson.h"
#include "TwinFrames.h"
#include "TwinWarehouseActor.h"
#include "UnrealClient.h"

namespace
{
	/** Frames to render after switching views before capturing (temporal AA history, streaming). */
	constexpr int32 SettleFrames = 30;
	constexpr float TopFovDeg = 75.0f;

	const TCHAR* ViewName(EAmrView View)
	{
		switch (View)
		{
		case EAmrView::Chase: return TEXT("chase");
		case EAmrView::Free: return TEXT("free");
		case EAmrView::Orbit: return TEXT("orbit");
		default: return TEXT("top");
		}
	}

	EAmrView ParseView(const FString& Name)
	{
		if (Name == TEXT("chase"))
		{
			return EAmrView::Chase;
		}
		return Name == TEXT("orbit") ? EAmrView::Orbit : EAmrView::Top;
	}
}

AAmrFleetGameMode::AAmrFleetGameMode()
{
	DefaultPawnClass = ASpectatorPawn::StaticClass();
	PlayerControllerClass = AAmrPlayerController::StaticClass();
	HUDClass = AAmrFleetHUD::StaticClass();
	PrimaryActorTick.bCanEverTick = true;
	PrimaryActorTick.bStartWithTickEnabled = true;
}

UTwinFleetSubsystem* AAmrFleetGameMode::Fleet() const
{
	return GetWorld() ? GetWorld()->GetSubsystem<UTwinFleetSubsystem>() : nullptr;
}

void AAmrFleetGameMode::StartPlay()
{
	Super::StartPlay();
	SetupTwin();
	Perf = MakeShared<FAmrPerfRecorder>();
	if (!Perf->Configure())
	{
		Perf.Reset();
	}

	const TCHAR* Cmd = FCommandLine::Get();
	FString Shots;
	const bool bShots = FParse::Value(Cmd, TEXT("AmrShots="), Shots, false);
	FParse::Value(Cmd, TEXT("AmrRecord="), RecordSeconds);
	if (!bShots && RecordSeconds <= 0.0)
	{
		return;
	}
	ShotDir = FPaths::Combine(FPaths::ProjectSavedDir(), RecordSeconds > 0.0 ? TEXT("Recordings") : TEXT("Screenshots"), TEXT("Amr"));
	FParse::Value(Cmd, TEXT("AmrShotDir="), ShotDir);
	FParse::Value(Cmd, TEXT("AmrShotDelay="), ShotDelay);
	bShotUI = FParse::Param(Cmd, TEXT("AmrShotUI"));
	ShotDir = FPaths::ConvertRelativePathToFull(ShotDir);
	ScreenshotHandle = UGameViewportClient::OnScreenshotCaptured().AddUObject(this, &AAmrFleetGameMode::HandleScreenshot);

	if (RecordSeconds > 0.0)
	{
		FParse::Value(Cmd, TEXT("AmrRecordFps="), RecordFps);
		RecordFps = FMath::Clamp(RecordFps, 1, 120);
		FString ViewArg;
		if (FParse::Value(Cmd, TEXT("AmrRecordView="), ViewArg))
		{
			RecordView = ParseView(ViewArg);
		}
		FParse::Value(Cmd, TEXT("AmrRecordTimeScale="), RecordTimeScale);
		FParse::Value(Cmd, TEXT("AmrOrbitDegPerSec="), OrbitDegPerSec);
		FParse::Value(Cmd, TEXT("AmrOrbitStart="), OrbitStartDeg);
		FParse::Value(Cmd, TEXT("AmrOrbitPitch="), OrbitPitchDeg);
		FParse::Value(Cmd, TEXT("AmrOrbitDistance="), OrbitDistance);
		RecordFrames = FMath::Max(1, FMath::RoundToInt(RecordSeconds * RecordFps));
		// Every rendered frame advances the fleet by exactly (1 / fps) * time scale, so the sequence plays back at the
		// chosen speed however slowly the frames are rendered and written.
		double Warmup = 0.0;
		FParse::Value(Cmd, TEXT("AmrRecordWarmup="), Warmup);
		if (UTwinFleetSubsystem* FleetSystem = Fleet())
		{
			FleetSystem->FixedTickSeconds = 1.0 / RecordFps;
			if (Warmup > 0.0)
			{
				FleetSystem->Advance(Warmup);
			}
		}
		// Old frames of an earlier recording in the same folder would be mixed into the sequence.
		TArray<FString> OldFrames;
		IFileManager::Get().FindFiles(OldFrames, *FPaths::Combine(ShotDir, TEXT("frame_*.png")), true, false);
		for (const FString& Name : OldFrames)
		{
			IFileManager::Get().Delete(*FPaths::Combine(ShotDir, Name));
		}
		if (bShots)
		{
			UE_LOG(LogAmrFleetTwin, Warning, TEXT("-AmrRecord given: -AmrShots ignored"));
		}
		UE_LOG(LogAmrFleetTwin, Log, TEXT("Recording %d frames (%.1f s at %d fps, view %s) to %s after %.1f s"), RecordFrames, RecordSeconds,
			RecordFps, ViewName(RecordView), *ShotDir, ShotDelay);
		return;
	}

	TArray<FString> Names;
	Shots.ParseIntoArray(Names, TEXT(","));
	for (const FString& Name : Names)
	{
		ShotViews.Add(ParseView(Name));
	}
	UE_LOG(LogAmrFleetTwin, Log, TEXT("Capturing %d view(s) to %s after %.1f s"), ShotViews.Num(), *ShotDir, ShotDelay);
}

void AAmrFleetGameMode::SetupTwin()
{
	UTwinFleetSubsystem* FleetSystem = Fleet();
	if (!FleetSystem)
	{
		SetupError = TEXT("no fleet subsystem");
		return;
	}

	FTwinScenario Scenario;
	Scenario.Id = TEXT("game");
	Scenario.NumRobots = 6;
	FString ScenarioPath;
	if (FParse::Value(FCommandLine::Get(), TEXT("AmrScenario="), ScenarioPath) && !FTwinScenario::LoadFile(ScenarioPath, Scenario, SetupError))
	{
		UE_LOG(LogAmrFleetTwin, Error, TEXT("Scenario:\n%s"), *SetupError);
		return;
	}
	if (!Scenario.ApplyCommandLine(FCommandLine::Get(), TEXT("Amr"), SetupError))
	{
		UE_LOG(LogAmrFleetTwin, Error, TEXT("%s"), *SetupError);
		return;
	}
	FParse::Value(FCommandLine::Get(), TEXT("AmrChase="), ChaseRobot);

	// The warehouse is built from the same layout file the fleet loads.
	FTwinLayout Layout;
	if (!FTwinLayout::LoadFile(TwinPaths::ResolveProjectPath(Scenario.LayoutPath), Layout, SetupError))
	{
		UE_LOG(LogAmrFleetTwin, Error, TEXT("Layout:\n%s"), *SetupError);
		return;
	}
	FActorSpawnParameters Params;
	Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;
	Warehouse = GetWorld()->SpawnActor<ATwinWarehouseActor>(ATwinWarehouseActor::StaticClass(), FTransform::Identity, Params);
	Warehouse->Build(Layout);
	FleetSystem->SetFrameToWorld(Warehouse->GetActorTransform());
	if (!FleetSystem->SetupScenario(Scenario, ATwinAmrActor::StaticClass(), SetupError))
	{
		UE_LOG(LogAmrFleetTwin, Error, TEXT("Fleet setup failed:\n%s"), *SetupError);
		return;
	}
	ChaseRobot = FMath::Clamp(ChaseRobot, 0, FMath::Max(FleetSystem->GetRobots().Num() - 1, 0));
	UE_LOG(LogAmrFleetTwin, Log, TEXT("Scenario %s: %d robots, traffic control %s, safety %s, seed %d"), *Scenario.Id, FleetSystem->GetRobots().Num(),
		Scenario.Config.Traffic.bEnabled ? TEXT("on") : TEXT("off"), LexToString(Scenario.Config.SafetyMode), Scenario.Config.Seed);

	// Cameras: fixed top view over the whole floor, and a chase camera that follows the first robot.
	// When the control panel is in view it covers the left (KPI), right (robots, queue) and top (bar) edges, so the
	// floor is fitted into the free area between them (screen fractions).
	const TCHAR* Cmd = FCommandLine::Get();
	FString ShotList;
	double RecordArg = 0.0;
	const bool bCapture = FParse::Value(Cmd, TEXT("AmrShots="), ShotList) || FParse::Value(Cmd, TEXT("AmrRecord="), RecordArg);
	const bool bPanelInView = !FParse::Param(Cmd, TEXT("AmrNoHUD")) && !FParse::Param(Cmd, TEXT("AmrTextHUD"))
		&& (!bCapture || FParse::Param(Cmd, TEXT("AmrShotUI")));
	FloorCenter = Layout.Bounds.Center;
	FloorSize = Layout.Bounds.Size;
	const double InsetLeft = bPanelInView ? 0.17 : 0.0;
	const double InsetRight = bPanelInView ? 0.26 : 0.0;
	const double InsetTop = bPanelInView ? 0.06 : 0.0;
	const double FreeWidth = 1.0 - InsetLeft - InsetRight;
	const double FreeHeight = 1.0 - InsetTop;
	const FVector2D Size = Layout.Bounds.Size;
	const double Aspect = 16.0 / 9.0;
	const double HalfWidth = 0.5 * FMath::Max(Size.X / FreeWidth, Size.Y * Aspect / FreeHeight) + 1.5;
	const double HalfHeight = HalfWidth / Aspect;
	const double Height = HalfWidth / FMath::Tan(FMath::DegreesToRadians(TopFovDeg * 0.5));
	// Screen x fraction s shows layout x = camera x + (2s - 1) * HalfWidth; screen y fraction t (from the top) shows
	// layout y = camera y + (1 - 2t) * HalfHeight. Put the layout centre in the middle of the free area.
	const double FreeCenterX = InsetLeft + 0.5 * FreeWidth;
	const double FreeCenterY = InsetTop + 0.5 * FreeHeight;
	const FVector2D CameraXY = Layout.Bounds.Center + FVector2D((1.0 - 2.0 * FreeCenterX) * HalfWidth, (2.0 * FreeCenterY - 1.0) * HalfHeight);
	TopCamera = GetWorld()->SpawnActor<ACameraActor>(ACameraActor::StaticClass(),
		// Yaw -90: screen up = layout +y (north), screen right = layout +x (east), same as the layout previews.
		FTransform(FRotator(-89.9, -90.0, 0.0), FleetSystem->LayoutToWorld(CameraXY, Height)), Params);
	TopCamera->GetCameraComponent()->SetFieldOfView(TopFovDeg);
	TopCamera->GetCameraComponent()->bConstrainAspectRatio = false;
	ChaseCamera = GetWorld()->SpawnActor<ACameraActor>(ACameraActor::StaticClass(), FTransform::Identity, Params);
	ChaseCamera->GetCameraComponent()->SetFieldOfView(70.0f);
	ChaseCamera->GetCameraComponent()->bConstrainAspectRatio = false;
	OrbitCamera = GetWorld()->SpawnActor<ACameraActor>(ACameraActor::StaticClass(), FTransform::Identity, Params);
	OrbitCamera->GetCameraComponent()->SetFieldOfView(62.0f);
	OrbitCamera->GetCameraComponent()->bConstrainAspectRatio = false;
	SetView(EAmrView::Top);
}

void AAmrFleetGameMode::SetView(EAmrView NewView)
{
	View = NewView;
	APlayerController* PlayerController = GetWorld() ? GetWorld()->GetFirstPlayerController() : nullptr;
	if (!PlayerController)
	{
		return;
	}
	switch (View)
	{
	case EAmrView::Top:
		PlayerController->SetViewTarget(TopCamera);
		break;
	case EAmrView::Chase:
		UpdateChaseCamera();
		PlayerController->SetViewTarget(ChaseCamera);
		break;
	case EAmrView::Orbit:
		UpdateOrbitCamera(0.0);
		PlayerController->SetViewTarget(OrbitCamera);
		break;
	default:
		PlayerController->SetViewTarget(PlayerController->GetPawn());
		break;
	}
}

void AAmrFleetGameMode::CycleView()
{
	SetView(static_cast<EAmrView>((static_cast<uint8>(View) + 1) % 3));
}

void AAmrFleetGameMode::FollowRobot(int32 RobotId)
{
	const UTwinFleetSubsystem* FleetSystem = Fleet();
	if (!FleetSystem || !FleetSystem->GetRobots().IsValidIndex(RobotId))
	{
		return;
	}
	ChaseRobot = RobotId;
	SetView(EAmrView::Chase);
}

void AAmrFleetGameMode::UpdateChaseCamera()
{
	const UTwinFleetSubsystem* FleetSystem = Fleet();
	if (!ChaseCamera || !FleetSystem || FleetSystem->GetRobots().Num() == 0)
	{
		return;
	}
	const FTwinFleetRobot& Robot = FleetSystem->GetRobots()[FMath::Min(ChaseRobot, FleetSystem->GetRobots().Num() - 1)];
	const FVector2D Position(Robot.State.X, Robot.State.Y);
	const FVector2D Back(-FMath::Cos(Robot.State.Yaw), -FMath::Sin(Robot.State.Yaw));
	const FVector Eye = FleetSystem->LayoutToWorld(Position + Back * 3.2, 2.2);
	const FVector Target = FleetSystem->LayoutToWorld(Position, 0.3);
	ChaseCamera->SetActorLocationAndRotation(Eye, (Target - Eye).Rotation());
}

void AAmrFleetGameMode::UpdateOrbitCamera(double Seconds)
{
	const UTwinFleetSubsystem* FleetSystem = Fleet();
	if (!OrbitCamera || !FleetSystem)
	{
		return;
	}
	// Oblique view looking down at the floor centre, starting south-west of it and turning counter-clockwise.
	const double Span = FMath::Max(FloorSize.X, FloorSize.Y);
	const double Angle = FMath::DegreesToRadians(OrbitStartDeg + OrbitDegPerSec * Seconds);
	const double Pitch = FMath::DegreesToRadians(OrbitPitchDeg);
	const double Distance = OrbitDistance * Span;
	const FVector2D Offset(FMath::Cos(Angle), FMath::Sin(Angle));
	const FVector Eye = FleetSystem->LayoutToWorld(FloorCenter + Offset * (Distance * FMath::Cos(Pitch)), Distance * FMath::Sin(Pitch));
	const FVector Target = FleetSystem->LayoutToWorld(FloorCenter, 0.0);
	OrbitCamera->SetActorLocationAndRotation(Eye, (Target - Eye).Rotation());
}

void AAmrFleetGameMode::TickRecording()
{
	if (bShotPending)
	{
		return;
	}
	if (!bRecording)
	{
		if (GetWorld()->GetTimeSeconds() < ShotDelay || (GShaderCompilingManager && GShaderCompilingManager->IsCompiling()))
		{
			return;
		}
		if (FramesInView == 0)
		{
			SetView(RecordView);
		}
		if (++FramesInView < SettleFrames)
		{
			return;
		}
		bRecording = true;
		RecordFrame = 0;
		UTwinFleetSubsystem* FleetSystem = Fleet();
		if (RecordTimeScale >= 0.0 && FleetSystem)
		{
			FleetSystem->TimeScale = RecordTimeScale;
		}
		UE_LOG(LogAmrFleetTwin, Log, TEXT("Recording started at sim time %.1f s"), FleetSystem ? FleetSystem->GetSim().GetSimTime() : -1.0);
	}
	if (RecordFrame >= RecordFrames)
	{
		UE_LOG(LogAmrFleetTwin, Log, TEXT("Recording done (%d frames) at sim time %.1f s, exiting"), RecordFrame,
			Fleet() ? Fleet()->GetSim().GetSimTime() : -1.0);
		RecordFrames = 0;
		FPlatformMisc::RequestExit(false, TEXT("AmrRecord"));
		return;
	}
	if (View == EAmrView::Orbit)
	{
		UpdateOrbitCamera(static_cast<double>(RecordFrame) / RecordFps);
	}
	bShotPending = true;
	FScreenshotRequest::RequestScreenshot(bShotUI);
}

void AAmrFleetGameMode::Tick(float DeltaSeconds)
{
	Super::Tick(DeltaSeconds);
	if (Perf && Perf->Tick(*GetWorld(), Fleet(), DeltaSeconds))
	{
		FPlatformMisc::RequestExit(false, TEXT("AmrPerf"));
	}
	if (View == EAmrView::Chase)
	{
		UpdateChaseCamera();
	}
	if (RecordFrames > 0)
	{
		TickRecording();
		return;
	}

	if (ShotViews.Num() == 0 || bShotPending)
	{
		return;
	}
	if (GetWorld()->GetTimeSeconds() < ShotDelay || (GShaderCompilingManager && GShaderCompilingManager->IsCompiling()))
	{
		return;
	}
	if (ShotIndex >= ShotViews.Num())
	{
		UE_LOG(LogAmrFleetTwin, Log, TEXT("Screenshots done, exiting"));
		ShotViews.Reset();
		FPlatformMisc::RequestExit(false, TEXT("AmrShots"));
		return;
	}
	if (FramesInView == 0)
	{
		SetView(ShotViews[ShotIndex]);
	}
	if (++FramesInView < SettleFrames)
	{
		return;
	}
	bShotPending = true;
	FScreenshotRequest::RequestScreenshot(bShotUI);
}

void AAmrFleetGameMode::HandleScreenshot(int32 Width, int32 Height, const TArray<FColor>& Colors)
{
	if (!bShotPending || (!bRecording && !ShotViews.IsValidIndex(ShotIndex)))
	{
		return;
	}
	TArray<FColor> Opaque = Colors;
	for (FColor& Color : Opaque)
	{
		Color.A = 255;
	}
	if (bRecording)
	{
		const FString FramePath = FPaths::Combine(ShotDir, FString::Printf(TEXT("frame_%05d.png"), RecordFrame));
		if (!FImageUtils::SaveImageByExtension(*FramePath, FImageView(Opaque.GetData(), Width, Height)))
		{
			UE_LOG(LogAmrFleetTwin, Error, TEXT("Frame %s (%dx%d): FAILED"), *FramePath, Width, Height);
		}
		else if (RecordFrame % 150 == 0)
		{
			UE_LOG(LogAmrFleetTwin, Log, TEXT("Frame %d / %d (%dx%d)"), RecordFrame, RecordFrames, Width, Height);
		}
		++RecordFrame;
		bShotPending = false;
		return;
	}
	const FString Path = FPaths::Combine(ShotDir, FString::Printf(TEXT("%s.png"), ViewName(ShotViews[ShotIndex])));
	const bool bSaved = FImageUtils::SaveImageByExtension(*Path, FImageView(Opaque.GetData(), Width, Height));
	UE_LOG(LogAmrFleetTwin, Log, TEXT("Screenshot %s (%dx%d): %s"), *Path, Width, Height, bSaved ? TEXT("saved") : TEXT("FAILED"));
	++ShotIndex;
	FramesInView = 0;
	bShotPending = false;
}

void AAmrFleetGameMode::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	UGameViewportClient::OnScreenshotCaptured().Remove(ScreenshotHandle);
	Super::EndPlay(EndPlayReason);
}
