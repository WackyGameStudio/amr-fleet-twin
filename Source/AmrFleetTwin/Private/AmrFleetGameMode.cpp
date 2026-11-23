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
		default: return TEXT("top");
		}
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

	FString Shots;
	if (FParse::Value(FCommandLine::Get(), TEXT("AmrShots="), Shots, false))
	{
		TArray<FString> Names;
		Shots.ParseIntoArray(Names, TEXT(","));
		for (const FString& Name : Names)
		{
			ShotViews.Add(Name == TEXT("chase") ? EAmrView::Chase : EAmrView::Top);
		}
		ShotDir = FPaths::Combine(FPaths::ProjectSavedDir(), TEXT("Screenshots"), TEXT("Amr"));
		FParse::Value(FCommandLine::Get(), TEXT("AmrShotDir="), ShotDir);
		FParse::Value(FCommandLine::Get(), TEXT("AmrShotDelay="), ShotDelay);
		bShotUI = FParse::Param(FCommandLine::Get(), TEXT("AmrShotUI"));
		ShotDir = FPaths::ConvertRelativePathToFull(ShotDir);
		ScreenshotHandle = UGameViewportClient::OnScreenshotCaptured().AddUObject(this, &AAmrFleetGameMode::HandleScreenshot);
		UE_LOG(LogAmrFleetTwin, Log, TEXT("Capturing %d view(s) to %s after %.1f s"), ShotViews.Num(), *ShotDir, ShotDelay);
	}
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
	const bool bPanelInView = !FParse::Param(Cmd, TEXT("AmrNoHUD")) && !FParse::Param(Cmd, TEXT("AmrTextHUD"))
		&& (!FParse::Value(Cmd, TEXT("AmrShots="), ShotList) || FParse::Param(Cmd, TEXT("AmrShotUI")));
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
	if (!bShotPending || !ShotViews.IsValidIndex(ShotIndex))
	{
		return;
	}
	TArray<FColor> Opaque = Colors;
	for (FColor& Color : Opaque)
	{
		Color.A = 255;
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
